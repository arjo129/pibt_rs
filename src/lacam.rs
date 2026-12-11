use crate::{GuidePreference, LookupError, NavGraph, PolygonBitmapGrid};
use ::rand::{Rng, SeedableRng, rngs::StdRng, seq::SliceRandom};
use std::{
    cmp::Ordering,
    collections::{BinaryHeap, HashMap, VecDeque},
    sync::atomic::{AtomicBool, Ordering as AtomicOrdering},
    time::{Duration, Instant},
};

/// Distance heuristic used to guide PIBT / LaCAM neighbor ordering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DistanceMetric {
    /// Unweighted hop count (BFS).
    HopCount,
    /// Centroid-to-centroid Euclidean shortest path (Dijkstra).
    Euclidean,
}

/// All-pairs shortest-path distance matrix with `f32` weights (`f32::INFINITY` if unreachable).
#[derive(Debug, Clone)]
pub struct WeightedDistanceMatrix {
    pub matrix: Vec<Vec<f32>>,
}

#[derive(Copy, Clone)]
struct DijkstraState {
    cost: f32,
    node: usize,
}

impl PartialEq for DijkstraState {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost && self.node == other.node
    }
}
impl Eq for DijkstraState {}
impl PartialOrd for DijkstraState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for DijkstraState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .partial_cmp(&self.cost)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.node.cmp(&other.node))
    }
}

#[inline]
fn is_blocked(blocked: Option<&[bool]>, node: usize) -> bool {
    blocked.and_then(|m| m.get(node).copied()).unwrap_or(false)
}

#[inline]
fn is_cancelled(cancel: Option<&AtomicBool>) -> bool {
    cancel.is_some_and(|flag| flag.load(AtomicOrdering::Relaxed))
}

impl WeightedDistanceMatrix {
    /// Computes all-pairs shortest paths using either unweighted BFS (`HopCount`)
    /// or Dijkstra weighted by Euclidean distance between polygon centroids (`Euclidean`).
    ///
    /// Edges with `GuidePreference::BACKWARD` are excluded (only `FORWARD` and `NONE`
    /// edges are traversed).
    pub fn from_nav_graph(nav: &NavGraph, metric: DistanceMetric) -> Self {
        Self::compute(nav, metric, None)
    }

    /// Computes all-pairs shortest paths while excluding any polygon `v` where
    /// `blocked.get(v) == Some(&true)`, and respecting edge `GuidePreference`.
    pub fn from_nav_graph_masked(nav: &NavGraph, metric: DistanceMetric, blocked: &[bool]) -> Self {
        Self::compute(nav, metric, Some(blocked))
    }

    fn compute(nav: &NavGraph, metric: DistanceMetric, blocked: Option<&[bool]>) -> Self {
        let n = nav.polygons.len();
        let mut matrix = vec![vec![f32::INFINITY; n]; n];

        match metric {
            DistanceMetric::HopCount => {
                let mut q = VecDeque::with_capacity(n);
                for start in 0..n {
                    if is_blocked(blocked, start) {
                        continue;
                    }
                    let row = &mut matrix[start];
                    row[start] = 0.0;
                    q.clear();
                    q.push_back(start);
                    while let Some(u) = q.pop_front() {
                        let next_d = row[u] + 1.0;
                        for &(v, guide) in &nav.connections[u] {
                            if !guide.is_traversable() || is_blocked(blocked, v) {
                                continue;
                            }
                            if row[v].is_infinite() {
                                row[v] = next_d;
                                q.push_back(v);
                            }
                        }
                    }
                }
            }
            DistanceMetric::Euclidean => {
                // Precompute edge lengths for traversable, unblocked edges
                let adj: Vec<Vec<(usize, f32)>> = (0..n)
                    .map(|u| {
                        if is_blocked(blocked, u) {
                            return Vec::new();
                        }
                        let cu = nav.polygons[u].centroid;
                        nav.connections[u]
                            .iter()
                            .filter(|&&(v, guide)| guide.is_traversable() && !is_blocked(blocked, v))
                            .map(|&(v, _)| {
                                let cv = nav.polygons[v].centroid;
                                let d = (cv.0 - cu.0).hypot(cv.1 - cu.1);
                                (v, d.max(1e-4))
                            })
                            .collect()
                    })
                    .collect();

                let mut heap = BinaryHeap::new();
                for start in 0..n {
                    if is_blocked(blocked, start) {
                        continue;
                    }
                    let row = &mut matrix[start];
                    row[start] = 0.0;
                    heap.clear();
                    heap.push(DijkstraState {
                        cost: 0.0,
                        node: start,
                    });
                    while let Some(DijkstraState { cost, node: u }) = heap.pop() {
                        if cost > row[u] + 1e-6 {
                            continue;
                        }
                        for &(v, w) in &adj[u] {
                            let next_cost = cost + w;
                            if next_cost + 1e-6 < row[v] {
                                row[v] = next_cost;
                                heap.push(DijkstraState {
                                    cost: next_cost,
                                    node: v,
                                });
                            }
                        }
                    }
                }
            }
        }

        Self { matrix }
    }

    #[inline]
    pub fn dist(&self, u: usize, v: usize) -> f32 {
        self.matrix[u][v]
    }
}

/// Low-level lazy constraint node in LaCAM.
#[derive(Clone, Debug)]
struct LNode {
    who: Vec<usize>,
    where_to: Vec<usize>,
}

impl LNode {
    fn root() -> Self {
        Self {
            who: Vec::new(),
            where_to: Vec::new(),
        }
    }

    fn extend(&self, agent: usize, node: usize) -> Self {
        let mut who = self.who.clone();
        let mut where_to = self.where_to.clone();
        who.push(agent);
        where_to.push(node);
        Self { who, where_to }
    }

    #[inline]
    fn depth(&self) -> usize {
        self.who.len()
    }
}

/// High-level search node over joint configurations in LaCAM / LaCAM*.
struct HNode {
    q: Vec<usize>,
    parent: Option<usize>,
    priorities: Vec<f32>,
    order: Vec<usize>,
    tree: VecDeque<LNode>,
    g: f32,
    h: f32,
    neighbors: Vec<usize>,
}

/// Result metadata returned by `LaCAMOverNavGraph`.
#[derive(Clone, Debug)]
pub struct LaCAMSolution {
    /// Sequence of polygon centroid positions: `trajectories[tick][agent]`.
    pub trajectories: Vec<Vec<(f32, f32)>>,
    /// Sequence of polygon node IDs: `node_paths[tick][agent]`.
    pub node_paths: Vec<Vec<usize>>,
    /// Number of high-level search iterations executed.
    pub iterations: usize,
    /// Number of unique configurations explored.
    pub explored_configs: usize,
}

/// LaCAM / LaCAM* (Lazy Constraints Addition Search) built directly on top of
/// `NavGraph` using constrained PIBT as its low-level configuration generator.
///
/// Unlike standalone PIBT (which requires biconnectedness for completeness),
/// LaCAM is complete on any connected `NavGraph`, including trees and degree-1 bays.
pub struct LaCAMOverNavGraph {
    pub nav_graph: NavGraph,
    pub distance_matrix: WeightedDistanceMatrix,
    pub bitmap: PolygonBitmapGrid,
    pub snap_distance: f32,
    pub metric: DistanceMetric,
    rng: StdRng,
}

impl LaCAMOverNavGraph {
    pub fn init(nav_graph: NavGraph, metric: DistanceMetric) -> Self {
        Self::init_with_bitmap_resolution(nav_graph, metric, 0.5)
    }

    pub fn init_with_bitmap_resolution(
        nav_graph: NavGraph,
        metric: DistanceMetric,
        bitmap_resolution: f32,
    ) -> Self {
        let distance_matrix = WeightedDistanceMatrix::from_nav_graph(&nav_graph, metric);
        let bitmap = nav_graph.build_bitmap_grid(bitmap_resolution);
        Self {
            nav_graph,
            distance_matrix,
            bitmap,
            snap_distance: 0.5,
            metric,
            rng: StdRng::seed_from_u64(42),
        }
    }

    pub fn set_seed(&mut self, seed: u64) {
        self.rng = StdRng::seed_from_u64(seed);
    }

    /// Configures the maximum distance to snap out-of-bounds start/goal coordinates
    /// to the nearest polygon boundary (set to `0.0` to disable snapping).
    pub fn set_snap_distance(&mut self, max_distance: f32) {
        self.snap_distance = max_distance.max(0.0);
    }

    /// Rebuilds the cached `PolygonBitmapGrid` at the given resolution.
    pub fn set_bitmap_resolution(&mut self, resolution: f32) {
        self.bitmap = self.nav_graph.build_bitmap_grid(resolution);
    }

    /// Maps continuous `(x, y)` start and goal coordinates to polygon node IDs using
    /// the cached `PolygonBitmapGrid` with nearest-polygon fallback up to `self.snap_distance`.
    pub fn lookup_nodes(
        &self,
        starts: &[(f32, f32)],
        ends: &[(f32, f32)],
    ) -> Result<(Vec<usize>, Vec<usize>), LookupError> {
        if starts.len() != ends.len() {
            return Err(LookupError::MismatchedAgentCount {
                starts: starts.len(),
                ends: ends.len(),
            });
        }
        let mut start_nodes = Vec::with_capacity(starts.len());
        for (agent, &(x, y)) in starts.iter().enumerate() {
            let poly = self
                .bitmap
                .get_polygon_at_or_nearest(x, y, &self.nav_graph, self.snap_distance)
                .ok_or(LookupError::StartOutOfBounds {
                    agent,
                    position: (x, y),
                })?;
            start_nodes.push(poly);
        }
        let mut goal_nodes = Vec::with_capacity(ends.len());
        for (agent, &(x, y)) in ends.iter().enumerate() {
            let poly = self
                .bitmap
                .get_polygon_at_or_nearest(x, y, &self.nav_graph, self.snap_distance)
                .ok_or(LookupError::GoalOutOfBounds {
                    agent,
                    position: (x, y),
                })?;
            goal_nodes.push(poly);
        }
        Ok((start_nodes, goal_nodes))
    }

    /// Solve from continuous `(x, y)` start/goal coordinates, stopping at the first solution.
    pub fn solve(
        &mut self,
        starts: &[(f32, f32)],
        ends: &[(f32, f32)],
        max_iterations: usize,
    ) -> Result<Option<LaCAMSolution>, LookupError> {
        let (start_nodes, goal_nodes) = self.lookup_nodes(starts, ends)?;
        Ok(self.solve_nodes(&start_nodes, &goal_nodes, max_iterations, None, None, None))
    }

    /// Anytime LaCAM*: searches up to `time_limit` (or `max_iterations`), continuously
    /// rewiring the configuration graph to minimize total transition cost.
    pub fn solve_anytime(
        &mut self,
        starts: &[(f32, f32)],
        ends: &[(f32, f32)],
        max_iterations: usize,
        time_limit: Duration,
    ) -> Result<Option<LaCAMSolution>, LookupError> {
        let (start_nodes, goal_nodes) = self.lookup_nodes(starts, ends)?;
        Ok(self.solve_nodes(
            &start_nodes,
            &goal_nodes,
            max_iterations,
            Some(time_limit),
            None,
            None,
        ))
    }

    /// Solve from continuous `(x, y)` coordinates with optional blocked-polygon mask,
    /// anytime budget, and cancellation flag.
    pub fn solve_with_options(
        &mut self,
        starts: &[(f32, f32)],
        ends: &[(f32, f32)],
        max_iterations: usize,
        anytime_budget: Option<Duration>,
        blocked: Option<&[bool]>,
        cancel: Option<&AtomicBool>,
    ) -> Result<Option<LaCAMSolution>, LookupError> {
        let (start_nodes, goal_nodes) = self.lookup_nodes(starts, ends)?;
        Ok(self.solve_nodes(
            &start_nodes,
            &goal_nodes,
            max_iterations,
            anytime_budget,
            blocked,
            cancel,
        ))
    }

    /// Core LaCAM / LaCAM* solver operating directly on polygon node IDs.
    /// - If `anytime_budget` is `None`: returns immediately upon reaching `goal_nodes` (LaCAM).
    /// - If `anytime_budget` is `Some(dur)`: continues searching and rewiring until `dur` elapses (LaCAM*).
    /// - If `blocked` is `Some(mask)`: excludes any polygon `v` where `mask.get(v) == Some(&true)`
    ///   without cloning or mutating `self.nav_graph`.
    /// - If `cancel` is `Some(flag)` and `flag.load(Ordering::Relaxed)` becomes `true`,
    ///   aborts immediately and returns `None`.
    pub fn solve_nodes(
        &mut self,
        start_nodes: &[usize],
        goal_nodes: &[usize],
        max_iterations: usize,
        anytime_budget: Option<Duration>,
        blocked: Option<&[bool]>,
        cancel: Option<&AtomicBool>,
    ) -> Option<LaCAMSolution> {
        if is_cancelled(cancel) {
            return None;
        }
        let n_agents = start_nodes.len();
        if n_agents == 0 || n_agents != goal_nodes.len() {
            return None;
        }
        let n_verts = self.nav_graph.polygons.len();

        // Bounds and blocked checks on starts/goals
        for i in 0..n_agents {
            if start_nodes[i] >= n_verts || goal_nodes[i] >= n_verts {
                return None;
            }
            if is_blocked(blocked, start_nodes[i]) || is_blocked(blocked, goal_nodes[i]) {
                return None;
            }
        }

        // Only recompute a masked distance matrix if at least one polygon is blocked
        let active_blocked = blocked.filter(|mask| mask.iter().any(|&b| b));
        let masked_dm = active_blocked.map(|mask| {
            WeightedDistanceMatrix::from_nav_graph_masked(&self.nav_graph, self.metric, mask)
        });
        let dm = masked_dm.as_ref().unwrap_or(&self.distance_matrix);

        if is_cancelled(cancel) {
            return None;
        }

        // Sanity check: all goals reachable from starts
        for i in 0..n_agents {
            if dm.dist(start_nodes[i], goal_nodes[i]).is_infinite() {
                return None;
            }
        }

        let start_time = Instant::now();
        let start_q = start_nodes.to_vec();
        let goal_q = goal_nodes.to_vec();

        // Initial priorities: normalized distance + small deterministic tie-breaker
        let max_d = (0..n_agents)
            .map(|i| dm.dist(start_q[i], goal_q[i]))
            .fold(1.0_f32, f32::max);
        let init_priorities: Vec<f32> = (0..n_agents)
            .map(|i| dm.dist(start_q[i], goal_q[i]) / max_d + (i as f32) * 1e-4)
            .collect();
        let init_order = sorted_agent_order(&init_priorities);
        let init_h = heuristic(dm, &start_q, &goal_q);

        let mut arena: Vec<HNode> = Vec::with_capacity(1024);
        let mut explored: HashMap<Vec<usize>, usize> = HashMap::new();
        let mut open: Vec<usize> = Vec::with_capacity(1024);

        arena.push(HNode {
            q: start_q.clone(),
            parent: None,
            priorities: init_priorities,
            order: init_order,
            tree: VecDeque::from([LNode::root()]),
            g: 0.0,
            h: init_h,
            neighbors: Vec::new(),
        });
        explored.insert(start_q, 0);
        open.push(0);

        let mut goal_node_idx: Option<usize> = None;
        let mut iterations = 0usize;

        // Reusable scratch buffers for constrained PIBT
        let mut occupied_now: Vec<Option<usize>> = vec![None; n_verts];
        let mut occupied_nxt: Vec<Option<usize>> = vec![None; n_verts];

        while let Some(&n_idx) = open.last() {
            if is_cancelled(cancel) {
                return None;
            }
            iterations += 1;
            if iterations > max_iterations {
                break;
            }
            if let Some(budget) = anytime_budget {
                if goal_node_idx.is_some() && start_time.elapsed() >= budget {
                    break;
                }
            }

            // Goal check
            if arena[n_idx].q == goal_q {
                goal_node_idx = Some(n_idx);
                if anytime_budget.is_none() {
                    break;
                }
                open.pop();
                continue;
            }

            // Bound pruning in LaCAM*
            if let Some(g_idx) = goal_node_idx {
                let best_g = arena[g_idx].g;
                if arena[n_idx].g + arena[n_idx].h >= best_g - 1e-5 {
                    open.pop();
                    continue;
                }
            }

            let Some(c) = arena[n_idx].tree.pop_front() else {
                open.pop();
                continue;
            };

            // Lazy constraint expansion: branch on the next agent in priority order
            if c.depth() < n_agents {
                let agent = arena[n_idx].order[c.depth()];
                let u = arena[n_idx].q[agent];
                let mut candidates =
                    candidate_vertices(&self.nav_graph, dm, active_blocked, u, goal_q[agent]);
                // Sort candidates by distance to goal, preferring FORWARD guide edges on ties
                candidates.sort_by(|&(a, ga), &(b, gb)| {
                    let da = dm.dist(a, goal_q[agent]);
                    let db = dm.dist(b, goal_q[agent]);
                    da.partial_cmp(&db)
                        .unwrap_or(Ordering::Equal)
                        .then_with(|| guide_rank(ga).cmp(&guide_rank(gb)))
                });
                for (v, _) in candidates {
                    arena[n_idx].tree.push_back(c.extend(agent, v));
                }
            }

            // Generate successor configuration via constrained PIBT
            let q_curr = arena[n_idx].q.clone();
            let order = arena[n_idx].order.clone();
            let Some(q_next) = generate_config_pibt(
                &self.nav_graph,
                dm,
                active_blocked,
                &mut self.rng,
                &q_curr,
                &goal_q,
                &order,
                &c,
                &mut occupied_now,
                &mut occupied_nxt,
            ) else {
                continue;
            };

            let step_cost = self.transition_cost(&q_curr, &q_next, &goal_q);

            if let Some(&existing_idx) = explored.get(&q_next) {
                if !arena[n_idx].neighbors.contains(&existing_idx) {
                    arena[n_idx].neighbors.push(existing_idx);
                }
                // Always rewire via Dijkstra if a lower-cost path to `existing_idx` is found,
                // so even non-anytime DFS collapses winding paths via shortcuts in `arena`.
                let new_g = arena[n_idx].g + step_cost;
                let improved = new_g + 1e-5 < arena[existing_idx].g;
                if improved {
                    arena[existing_idx].parent = Some(n_idx);
                    arena[existing_idx].g = new_g;
                    self.rewire_dijkstra(&mut arena, existing_idx, &goal_q);
                }
                // Also check the reverse edge `existing_idx -> n_idx` when every agent's reverse
                // move is traversable (e.g. bidirectional `NONE` edges). During DFS, back-edges
                // from deep nodes to earlier ancestors have `g(n_idx) > g(existing_idx)`, so
                // rewiring the reverse direction immediately collapses long DFS snakes.
                if existing_idx != n_idx
                    && self.is_transition_traversable(&arena[existing_idx].q, &q_curr)
                {
                    if !arena[existing_idx].neighbors.contains(&n_idx) {
                        arena[existing_idx].neighbors.push(n_idx);
                    }
                    let rev_cost = self.transition_cost(&arena[existing_idx].q, &q_curr, &goal_q);
                    let rev_g = arena[existing_idx].g + rev_cost;
                    if rev_g + 1e-5 < arena[n_idx].g {
                        arena[n_idx].parent = Some(existing_idx);
                        arena[n_idx].g = rev_g;
                        self.rewire_dijkstra(&mut arena, n_idx, &goal_q);
                    }
                }
                // In anytime LaCAM*, only re-push `existing_idx` after an initial solution is
                // found (and only when it still has unexpanded constraints and can improve the
                // incumbent). Re-pushing unconditionally before a solution is found causes LIFO
                // ping-pong between already-explored nodes.
                if anytime_budget.is_some()
                    && existing_idx != n_idx
                    && !arena[existing_idx].tree.is_empty()
                {
                    if let Some(g_idx) = goal_node_idx {
                        if arena[existing_idx].g + arena[existing_idx].h < arena[g_idx].g - 1e-5
                            && (improved || self.rng.random_bool(0.05))
                        {
                            open.push(existing_idx);
                        }
                    }
                }
                continue;
            }

            // Brand new configuration
            let new_priorities: Vec<f32> = (0..n_agents)
                .map(|i| {
                    if q_next[i] == goal_q[i] {
                        (i as f32) * 1e-4
                    } else {
                        arena[n_idx].priorities[i] + 1.0
                    }
                })
                .collect();
            let new_order = sorted_agent_order(&new_priorities);
            let new_g = arena[n_idx].g + step_cost;
            let new_h = heuristic(dm, &q_next, &goal_q);
            let new_idx = arena.len();

            let mut new_neighbors = Vec::new();
            if self.is_transition_traversable(&q_next, &q_curr) {
                new_neighbors.push(n_idx);
            }

            arena[n_idx].neighbors.push(new_idx);
            arena.push(HNode {
                q: q_next.clone(),
                parent: Some(n_idx),
                priorities: new_priorities,
                order: new_order,
                tree: VecDeque::from([LNode::root()]),
                g: new_g,
                h: new_h,
                neighbors: new_neighbors,
            });
            explored.insert(q_next, new_idx);
            open.push(new_idx);
        }

        let g_idx = goal_node_idx?;
        let mut node_paths = Vec::new();
        let mut cur = Some(g_idx);
        while let Some(idx) = cur {
            node_paths.push(arena[idx].q.clone());
            cur = arena[idx].parent;
        }
        node_paths.reverse();

        let trajectories: Vec<Vec<(f32, f32)>> = node_paths
            .iter()
            .map(|cfg| {
                cfg.iter()
                    .map(|&v| self.nav_graph.polygons[v].centroid)
                    .collect()
            })
            .collect();

        Some(LaCAMSolution {
            trajectories,
            node_paths,
            iterations,
            explored_configs: explored.len(),
        })
    }

    /// Returns `true` if every agent's move `q_from[i] -> q_to[i]` is either a wait or
    /// follows a traversable edge in `self.nav_graph` (respecting `GuidePreference`).
    fn is_transition_traversable(&self, q_from: &[usize], q_to: &[usize]) -> bool {
        q_from.iter().zip(q_to.iter()).all(|(&u, &v)| {
            u == v
                || self.nav_graph.connections[u]
                    .iter()
                    .any(|&(nbr, g)| nbr == v && g.is_traversable())
        })
    }

    fn transition_cost(&self, q_from: &[usize], q_to: &[usize], goals: &[usize]) -> f32 {
        let mut cost = 0.0_f32;
        for i in 0..q_from.len() {
            if q_from[i] == goals[i] && q_to[i] == goals[i] {
                continue;
            }
            match self.metric {
                DistanceMetric::HopCount => cost += 1.0,
                DistanceMetric::Euclidean => {
                    if q_from[i] == q_to[i] {
                        // Small wait penalty so agents prefer moving when equidistant
                        cost += 0.5;
                    } else {
                        let a = self.nav_graph.polygons[q_from[i]].centroid;
                        let b = self.nav_graph.polygons[q_to[i]].centroid;
                        cost += (b.0 - a.0).hypot(b.1 - a.1);
                    }
                }
            }
        }
        cost
    }

    fn rewire_dijkstra(&self, arena: &mut [HNode], start_idx: usize, goals: &[usize]) {
        let mut heap = BinaryHeap::new();
        heap.push(DijkstraState {
            cost: arena[start_idx].g,
            node: start_idx,
        });
        while let Some(DijkstraState { cost, node: u }) = heap.pop() {
            if cost > arena[u].g + 1e-5 {
                continue;
            }
            let neighbors = arena[u].neighbors.clone();
            for v in neighbors {
                let edge_c = self.transition_cost(&arena[u].q, &arena[v].q, goals);
                let cand_g = cost + edge_c;
                if cand_g + 1e-5 < arena[v].g {
                    arena[v].g = cand_g;
                    arena[v].parent = Some(u);
                    heap.push(DijkstraState {
                        cost: cand_g,
                        node: v,
                    });
                }
            }
        }
    }
}

/// Tie-break rank for `GuidePreference`: prefer guided `FORWARD` edges over unguided `NONE`
/// edges (and wait actions) when distances to goal are equal.
#[inline]
fn guide_rank(guide: Option<GuidePreference>) -> u8 {
    match guide {
        Some(GuidePreference::FORWARD) => 0,
        Some(GuidePreference::NONE) => 1,
        None => 2, // Wait action
        Some(GuidePreference::BACKWARD) => 3,
    }
}

fn candidate_vertices(
    nav_graph: &NavGraph,
    dm: &WeightedDistanceMatrix,
    blocked: Option<&[bool]>,
    u: usize,
    goal: usize,
) -> Vec<(usize, Option<GuidePreference>)> {
    let mut cands: Vec<(usize, Option<GuidePreference>)> = nav_graph.connections[u]
        .iter()
        .filter(|&&(v, guide)| {
            guide.is_traversable() && !is_blocked(blocked, v) && !dm.dist(v, goal).is_infinite()
        })
        .map(|&(v, guide)| (v, Some(guide)))
        .collect();
    if !is_blocked(blocked, u) {
        cands.push((u, None)); // Wait action is legal if current polygon is unblocked
    }
    cands
}

fn heuristic(dm: &WeightedDistanceMatrix, q: &[usize], goals: &[usize]) -> f32 {
    q.iter()
        .enumerate()
        .map(|(i, &u)| dm.dist(u, goals[i]))
        .sum()
}

/// Constrained PIBT successor configuration generator.
#[allow(clippy::too_many_arguments)]
fn generate_config_pibt(
    nav_graph: &NavGraph,
    dm: &WeightedDistanceMatrix,
    blocked: Option<&[bool]>,
    rng: &mut StdRng,
    q_from: &[usize],
    goals: &[usize],
    order: &[usize],
    constraint: &LNode,
    occupied_now: &mut [Option<usize>],
    occupied_nxt: &mut [Option<usize>],
) -> Option<Vec<usize>> {
    let n_agents = q_from.len();
    let mut q_to: Vec<Option<usize>> = vec![None; n_agents];

    // Populate occupied_now
    for (a, &u) in q_from.iter().enumerate() {
        occupied_now[u] = Some(a);
    }

    let mut valid = true;

    // 1. Apply hard constraints from LNode
    for (&a, &v) in constraint.who.iter().zip(constraint.where_to.iter()) {
        if is_blocked(blocked, v) || occupied_nxt[v].is_some() {
            valid = false;
            break;
        }
        // Swap conflict with an already-assigned agent
        if let Some(other) = occupied_now[v] {
            if other != a && q_to[other] == Some(q_from[a]) {
                valid = false;
                break;
            }
        }
        occupied_nxt[v] = Some(a);
        q_to[a] = Some(v);
    }

    // 2. Plan remaining unconstrained agents via recursive PIBT
    if valid {
        for &a in order {
            if q_to[a].is_none() {
                if !pibt_step(
                    nav_graph,
                    dm,
                    blocked,
                    rng,
                    a,
                    q_from,
                    goals,
                    &mut q_to,
                    occupied_now,
                    occupied_nxt,
                ) {
                    valid = false;
                    break;
                }
            }
        }
    }

    // Clean up reusable occupancy tables
    for &u in q_from {
        occupied_now[u] = None;
    }
    for v in q_to.iter().flatten() {
        occupied_nxt[*v] = None;
    }

    if valid {
        Some(q_to.into_iter().map(|v| v.unwrap()).collect())
    } else {
        None
    }
}

#[allow(clippy::too_many_arguments)]
fn pibt_step(
    nav_graph: &NavGraph,
    dm: &WeightedDistanceMatrix,
    blocked: Option<&[bool]>,
    rng: &mut StdRng,
    agent: usize,
    q_from: &[usize],
    goals: &[usize],
    q_to: &mut [Option<usize>],
    occupied_now: &[Option<usize>],
    occupied_nxt: &mut [Option<usize>],
) -> bool {
    let u = q_from[agent];
    let goal = goals[agent];
    let mut cands = candidate_vertices(nav_graph, dm, blocked, u, goal);
    cands.shuffle(rng);
    cands.sort_by(|&(a, ga), &(b, gb)| {
        let da = dm.dist(a, goal);
        let db = dm.dist(b, goal);
        da.partial_cmp(&db)
            .unwrap_or(Ordering::Equal)
            .then_with(|| guide_rank(ga).cmp(&guide_rank(gb)))
            .then_with(|| {
                // Tie-break: prefer unoccupied vertices
                let oa = occupied_now[a].is_some();
                let ob = occupied_now[b].is_some();
                oa.cmp(&ob)
            })
    });

    for (v, _) in cands {
        // Vertex conflict
        if occupied_nxt[v].is_some() {
            continue;
        }
        // Swap conflict
        if let Some(other) = occupied_now[v] {
            if other != agent && q_to[other] == Some(u) {
                continue;
            }
        }

        // Tentatively reserve v
        occupied_nxt[v] = Some(agent);
        q_to[agent] = Some(v);

        // Priority inheritance if another unassigned agent is currently at v
        if let Some(other) = occupied_now[v] {
            if other != agent && q_to[other].is_none() {
                if !pibt_step(
                    nav_graph,
                    dm,
                    blocked,
                    rng,
                    other,
                    q_from,
                    goals,
                    q_to,
                    occupied_now,
                    occupied_nxt,
                ) {
                    occupied_nxt[v] = None;
                    q_to[agent] = None;
                    continue;
                }
            }
        }

        return true;
    }

    false
}

fn sorted_agent_order(priorities: &[f32]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..priorities.len()).collect();
    order.sort_by(|&a, &b| {
        priorities[b]
            .partial_cmp(&priorities[a])
            .unwrap_or(Ordering::Equal)
    });
    order
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::generate_grid;
    use std::sync::Arc;

    #[test]
    fn test_weighted_distance_matrix_masked() {
        // 3x3 grid:
        // 0 1 2
        // 3 4 5
        // 6 7 8
        let nav = generate_grid((0.0, 0.0), 10.0, 3, 3);
        let mut blocked = vec![false; nav.polygons.len()];
        // Block the entire middle column (3, 4, 5) except node 5
        blocked[3] = true;
        blocked[4] = true;

        for metric in [DistanceMetric::HopCount, DistanceMetric::Euclidean] {
            let dm = WeightedDistanceMatrix::from_nav_graph_masked(&nav, metric, &blocked);
            // Blocked nodes are unreachable
            assert!(dm.dist(0, 4).is_infinite());
            assert!(dm.dist(4, 0).is_infinite());
            assert!(dm.dist(3, 3).is_infinite());

            // Path from 0 -> 6 must detour through 1 -> 2 -> 5 -> 8 -> 7 -> 6 (6 hops)
            if metric == DistanceMetric::HopCount {
                assert_eq!(dm.dist(0, 6), 6.0);
            } else {
                assert!((dm.dist(0, 6) - 60.0).abs() < 1e-3);
            }
        }
    }

    #[test]
    fn test_lacam_blocked_mask_routes_around_without_mutating_navgraph() {
        let nav = generate_grid((0.0, 0.0), 10.0, 3, 3);
        let mut solver = LaCAMOverNavGraph::init(nav, DistanceMetric::Euclidean);

        // Block center node 4 and node 3 so path 0 -> 6 must go around the right side
        let mut blocked = vec![false; 9];
        blocked[3] = true;
        blocked[4] = true;

        let sol = solver
            .solve_nodes(&[0], &[6], 10_000, None, Some(&blocked), None)
            .expect("should route around blocked polygons");
        assert_eq!(sol.node_paths.first().unwrap(), &vec![0]);
        assert_eq!(sol.node_paths.last().unwrap(), &vec![6]);
        for cfg in &sol.node_paths {
            assert!(!blocked[cfg[0]], "agent entered blocked polygon {}", cfg[0]);
        }

        // Start or goal blocked returns None
        assert!(
            solver
                .solve_nodes(&[4], &[6], 10_000, None, Some(&blocked), None)
                .is_none()
        );
        assert!(
            solver
                .solve_nodes(&[0], &[4], 10_000, None, Some(&blocked), None)
                .is_none()
        );

        // Blocking full cut (3, 4, 5) makes 0 -> 6 unreachable
        blocked[5] = true;
        assert!(
            solver
                .solve_nodes(&[0], &[6], 10_000, None, Some(&blocked), None)
                .is_none()
        );

        // Unmasked solve on the same solver still uses the intact graph (2 hops: 0 -> 3 -> 6)
        let unmasked = solver
            .solve_nodes(&[0], &[6], 10_000, None, None, None)
            .expect("unmasked solve should succeed");
        assert_eq!(unmasked.node_paths.len(), 3);
    }

    #[test]
    fn test_guide_preference_directed_ring() {
        // 4-node one-way ring: 0 -> 1 -> 2 -> 3 -> 0
        let mut nav = NavGraph::default();
        let n0 = nav.add_rectangle(0.0, 0.0, 10.0, 10.0);
        let n1 = nav.add_rectangle(10.0, 0.0, 10.0, 10.0);
        let n2 = nav.add_rectangle(10.0, 10.0, 10.0, 10.0);
        let n3 = nav.add_rectangle(0.0, 10.0, 10.0, 10.0);
        nav.add_edge(n0, n1, GuidePreference::FORWARD);
        nav.add_edge(n1, n2, GuidePreference::FORWARD);
        nav.add_edge(n2, n3, GuidePreference::FORWARD);
        nav.add_edge(n3, n0, GuidePreference::FORWARD);

        for metric in [DistanceMetric::HopCount, DistanceMetric::Euclidean] {
            let dm = WeightedDistanceMatrix::from_nav_graph(&nav, metric);
            if metric == DistanceMetric::HopCount {
                assert_eq!(dm.dist(n0, n1), 1.0);
                // Cannot go directly 0 -> 3 (BACKWARD); must go 0 -> 1 -> 2 -> 3
                assert_eq!(dm.dist(n0, n3), 3.0);
            } else {
                assert!((dm.dist(n0, n1) - 10.0).abs() < 1e-3);
                assert!((dm.dist(n0, n3) - 30.0).abs() < 1e-3);
            }

            let mut solver = LaCAMOverNavGraph::init(nav.clone(), metric);
            // Two agents swapping on a one-way ring must strictly follow FORWARD edges
            let sol = solver
                .solve_nodes(&[n0, n2], &[n3, n1], 10_000, None, None, None)
                .expect("should solve on directed ring");
            assert_eq!(sol.node_paths.last().unwrap(), &vec![n3, n1]);

            for w in sol.node_paths.windows(2) {
                for a in 0..2 {
                    let u = w[0][a];
                    let v = w[1][a];
                    if u != v {
                        let edge_allowed = nav.connections[u]
                            .iter()
                            .any(|&(nbr, g)| nbr == v && g.is_traversable());
                        assert!(
                            edge_allowed,
                            "agent {a} traversed disallowed edge {u} -> {v}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn test_guide_preference_tie_breaks_toward_forward() {
        // Diamond graph: 0 -> 1 -> 3 (FORWARD) vs 0 -> 2 -> 3 (NONE), equal Euclidean length
        let mut nav = NavGraph::default();
        let n0 = nav.add_rectangle(0.0, 10.0, 10.0, 10.0);
        let n1 = nav.add_rectangle(10.0, 0.0, 10.0, 10.0);
        let n2 = nav.add_rectangle(10.0, 20.0, 10.0, 10.0);
        let n3 = nav.add_rectangle(20.0, 10.0, 10.0, 10.0);
        nav.add_edge(n0, n1, GuidePreference::FORWARD);
        nav.add_edge(n1, n3, GuidePreference::FORWARD);
        nav.add_edge(n0, n2, GuidePreference::NONE);
        nav.add_edge(n2, n3, GuidePreference::NONE);

        let mut solver = LaCAMOverNavGraph::init(nav, DistanceMetric::Euclidean);
        let sol = solver
            .solve_nodes(&[n0], &[n3], 1_000, None, None, None)
            .expect("should solve diamond");
        assert_eq!(sol.node_paths, vec![vec![n0], vec![n1], vec![n3]]);
    }

    #[test]
    fn test_guide_preference_backward_only_unreachable() {
        // Directed corridor: 0 -> 1 -> 2 (0->1 added as FORWARD, 2->1 added as BACKWARD)
        let mut nav = NavGraph::default();
        let n0 = nav.add_rectangle(0.0, 0.0, 10.0, 10.0);
        let n1 = nav.add_rectangle(10.0, 0.0, 10.0, 10.0);
        let n2 = nav.add_rectangle(20.0, 0.0, 10.0, 10.0);
        nav.add_edge(n0, n1, GuidePreference::FORWARD);
        // Adding (n2, n1, BACKWARD) means n2 -> n1 is BACKWARD and n1 -> n2 is FORWARD
        nav.add_edge(n2, n1, GuidePreference::BACKWARD);

        for metric in [DistanceMetric::HopCount, DistanceMetric::Euclidean] {
            let dm = WeightedDistanceMatrix::from_nav_graph(&nav, metric);
            assert!(dm.dist(n0, n2).is_finite());
            assert!(dm.dist(n2, n0).is_infinite());
            assert!(dm.dist(n1, n0).is_infinite());
            assert!(dm.dist(n2, n1).is_infinite());

            let mut solver = LaCAMOverNavGraph::init(nav.clone(), metric);
            let fwd = solver
                .solve_nodes(&[n0], &[n2], 1_000, None, None, None)
                .expect("forward traversal 0 -> 1 -> 2 should succeed");
            assert_eq!(fwd.node_paths, vec![vec![n0], vec![n1], vec![n2]]);

            // Reverse traversal is strictly forbidden
            assert!(
                solver
                    .solve_nodes(&[n2], &[n0], 1_000, None, None, None)
                    .is_none()
            );
        }
    }

    #[test]
    fn test_guide_preference_combined_with_blocked_mask() {
        // 0 -> 1 -> 3 (FORWARD lane)
        // 0 -> 2 -> 3 (NONE lane)
        // 3 -> 4 -> 0 (FORWARD return lane, so 0 -> 4 is BACKWARD)
        let mut nav = NavGraph::default();
        let n0 = nav.add_rectangle(0.0, 10.0, 10.0, 10.0);
        let n1 = nav.add_rectangle(10.0, 0.0, 10.0, 10.0);
        let n2 = nav.add_rectangle(10.0, 20.0, 10.0, 10.0);
        let n3 = nav.add_rectangle(20.0, 10.0, 10.0, 10.0);
        let n4 = nav.add_rectangle(10.0, 30.0, 10.0, 10.0);
        nav.add_edge(n0, n1, GuidePreference::FORWARD);
        nav.add_edge(n1, n3, GuidePreference::FORWARD);
        nav.add_edge(n0, n2, GuidePreference::NONE);
        nav.add_edge(n2, n3, GuidePreference::NONE);
        nav.add_edge(n3, n4, GuidePreference::FORWARD);
        nav.add_edge(n4, n0, GuidePreference::FORWARD);

        let mut solver = LaCAMOverNavGraph::init(nav, DistanceMetric::Euclidean);

        // Blocking the FORWARD lane (n1) forces fallback to the NONE lane (n2),
        // without ever violating the BACKWARD edge 0 -> 4.
        let mut blocked = vec![false; 5];
        blocked[n1] = true;
        let sol = solver
            .solve_nodes(&[n0], &[n3], 1_000, None, Some(&blocked), None)
            .expect("should fall back to unblocked NONE lane");
        assert_eq!(sol.node_paths, vec![vec![n0], vec![n2], vec![n3]]);

        // Blocking both n1 and n2 leaves only the BACKWARD path 0 <- 4 <- 3, so unreachable.
        blocked[n2] = true;
        assert!(
            solver
                .solve_nodes(&[n0], &[n3], 1_000, None, Some(&blocked), None)
                .is_none()
        );
    }

    #[test]
    fn test_guide_preference_pibt_push_never_goes_backward() {
        // Directed main lane: 0 -> 1 -> 2 (FORWARD), with a bidirectional side bay at 1 <-> 3 (NONE).
        // Agent 0 sits at 1 (goal 1); Agent 1 starts at 0 (goal 2).
        // When Agent 1 pushes Agent 0 out of 1, Agent 0 must step into 3 (or 2), NEVER backward to 0.
        let mut nav = NavGraph::default();
        let n0 = nav.add_rectangle(0.0, 0.0, 10.0, 10.0);
        let n1 = nav.add_rectangle(10.0, 0.0, 10.0, 10.0);
        let n2 = nav.add_rectangle(20.0, 0.0, 10.0, 10.0);
        let n3 = nav.add_rectangle(10.0, 10.0, 10.0, 10.0);
        nav.add_edge(n0, n1, GuidePreference::FORWARD);
        nav.add_edge(n1, n2, GuidePreference::FORWARD);
        nav.add_edge(n1, n3, GuidePreference::NONE);

        let mut solver = LaCAMOverNavGraph::init(nav.clone(), DistanceMetric::Euclidean);
        let sol = solver
            .solve_nodes(&[n1, n0], &[n1, n2], 10_000, None, None, None)
            .expect("agent 0 should yield into side bay so agent 1 reaches 2");
        assert_eq!(sol.node_paths.last().unwrap(), &vec![n1, n2]);

        for w in sol.node_paths.windows(2) {
            for a in 0..2 {
                let u = w[0][a];
                let v = w[1][a];
                if u != v {
                    let allowed = nav.connections[u]
                        .iter()
                        .any(|&(nbr, g)| nbr == v && g.is_traversable());
                    assert!(allowed, "agent {a} pushed along disallowed edge {u} -> {v}");
                }
            }
        }
    }

    #[test]
    fn test_lacam_cancellation() {
        let nav = generate_grid((0.0, 0.0), 10.0, 4, 4);
        let mut solver = LaCAMOverNavGraph::init(nav, DistanceMetric::Euclidean);

        // 1. Pre-cancelled flag returns None immediately
        let cancel_now = AtomicBool::new(true);
        assert!(
            solver
                .solve_nodes(&[0], &[15], 10_000, None, None, Some(&cancel_now))
                .is_none()
        );

        // 2. Uncancelled flag succeeds normally
        let not_cancelled = AtomicBool::new(false);
        assert!(
            solver
                .solve_nodes(&[0], &[15], 10_000, None, None, Some(&not_cancelled))
                .is_some()
        );

        // 3. Cancellation during a long anytime budget on a larger instance aborts promptly
        let large_nav = generate_grid((0.0, 0.0), 10.0, 6, 6);
        let mut large_solver = LaCAMOverNavGraph::init(large_nav, DistanceMetric::Euclidean);
        let cancel_async = Arc::new(AtomicBool::new(false));
        let trigger = Arc::clone(&cancel_async);
        let handle = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(10));
            trigger.store(true, AtomicOrdering::Relaxed);
        });

        let start = Instant::now();
        let res = large_solver.solve_nodes(
            &[0, 1, 2, 3, 35, 34, 33, 32],
            &[35, 34, 33, 32, 0, 1, 2, 3],
            usize::MAX,
            Some(Duration::from_secs(10)),
            None,
            Some(&cancel_async),
        );
        let elapsed = start.elapsed();
        handle.join().unwrap();

        assert!(res.is_none(), "cancelled solve_nodes should return None");
        assert!(
            elapsed < Duration::from_secs(2),
            "cancellation should abort promptly, took {elapsed:?}"
        );
    }

    #[test]
    fn test_lacam_cached_lookup_snap_and_errors() {
        let nav = generate_grid((0.0, 0.0), 10.0, 3, 3);
        let mut solver = LaCAMOverNavGraph::init(nav.clone(), DistanceMetric::Euclidean);
        solver.set_snap_distance(1.0);

        // Slightly outside polygon 0 ([0,10]x[0,10]) by 0.4 units -> snaps cleanly to polygon 0
        let drifted_start = (-0.4, 5.0);
        let drifted_goal = (30.4, 25.0);
        let sol = solver
            .solve(&[drifted_start], &[drifted_goal], 10_000)
            .expect("within snap distance should not error")
            .expect("should find path");
        assert_eq!(sol.node_paths.first().unwrap(), &vec![0]);
        assert_eq!(sol.node_paths.last().unwrap(), &vec![8]);

        // Far outside snap distance -> returns Err(LookupError::StartOutOfBounds)
        let err = solver
            .solve(&[(-50.0, -50.0)], &[nav.polygons[8].centroid], 10_000)
            .unwrap_err();
        assert_eq!(
            err,
            LookupError::StartOutOfBounds {
                agent: 0,
                position: (-50.0, -50.0)
            }
        );

        // Goal out of bounds -> returns Err(LookupError::GoalOutOfBounds)
        let err = solver
            .solve(&[nav.polygons[0].centroid], &[(500.0, 500.0)], 10_000)
            .unwrap_err();
        assert_eq!(
            err,
            LookupError::GoalOutOfBounds {
                agent: 0,
                position: (500.0, 500.0)
            }
        );

        // Mismatched agent count -> returns Err(LookupError::MismatchedAgentCount)
        let err = solver
            .solve(&[nav.polygons[0].centroid], &[], 10_000)
            .unwrap_err();
        assert_eq!(
            err,
            LookupError::MismatchedAgentCount { starts: 1, ends: 0 }
        );
    }

    fn build_t_junction_nav_graph() -> (NavGraph, Vec<usize>, Vec<usize>) {
        // Horizontal corridor: 0 - 1 - 2 - 3 - 4 - 5 - 6 (y = 0)
        // Vertical stem off node 3: 3 - 7 - 8 - 9 (x = 30, y = 10, 20, 30)
        let mut nav = NavGraph::default();
        let horiz: Vec<usize> = (0..7)
            .map(|i| nav.add_rectangle(i as f32 * 10.0, 0.0, 10.0, 10.0))
            .collect();
        for w in horiz.windows(2) {
            nav.add_edge(w[0], w[1], GuidePreference::NONE);
        }
        let stem: Vec<usize> = (1..=3)
            .map(|j| nav.add_rectangle(30.0, j as f32 * 10.0, 10.0, 10.0))
            .collect();
        nav.add_edge(horiz[3], stem[0], GuidePreference::NONE);
        for w in stem.windows(2) {
            nav.add_edge(w[0], w[1], GuidePreference::NONE);
        }
        // 5 agents swapping across the T-junction:
        // Agents 0,1 on left arm -> right arm; Agents 2,3 on right arm -> left arm;
        // Agent 4 on stem -> left/right arm via junction.
        let starts = vec![horiz[0], horiz[1], horiz[5], horiz[6], stem[2]];
        let goals = vec![horiz[6], horiz[5], horiz[0], horiz[1], horiz[2]];
        (nav, starts, goals)
    }

    fn assert_valid_collision_free(nav: &NavGraph, sol: &LaCAMSolution, starts: &[usize], goals: &[usize]) {
        assert_eq!(sol.node_paths.first().unwrap().as_slice(), starts);
        assert_eq!(sol.node_paths.last().unwrap().as_slice(), goals);
        let n = starts.len();
        for w in sol.node_paths.windows(2) {
            let (prev, next) = (&w[0], &w[1]);
            // Valid edges
            for i in 0..n {
                if prev[i] != next[i] {
                    let allowed = nav.connections[prev[i]]
                        .iter()
                        .any(|&(nbr, g)| nbr == next[i] && g.is_traversable());
                    assert!(allowed, "invalid move {} -> {} for agent {i}", prev[i], next[i]);
                }
            }
            // No vertex or edge-swap collisions
            for i in 0..n {
                for j in (i + 1)..n {
                    assert_ne!(next[i], next[j], "vertex collision at {}", next[i]);
                    assert!(
                        !(prev[i] == next[j] && prev[j] == next[i]),
                        "swap collision between agents {i} and {j}"
                    );
                }
            }
        }
    }

    #[test]
    fn test_lacam_t_junction_dfs_shortens_path_and_anytime_no_ping_pong() {
        let (nav, starts, goals) = build_t_junction_nav_graph();

        // 1. Non-anytime DFS must still collapse winding paths via Dijkstra rewiring
        let mut dfs_solver = LaCAMOverNavGraph::init(nav.clone(), DistanceMetric::Euclidean);
        let dfs_sol = dfs_solver
            .solve_nodes(&starts, &goals, 50_000, None, None, None)
            .expect("DFS should solve 5-agent T-junction");
        assert_valid_collision_free(&nav, &dfs_sol, &starts, &goals);
        assert!(
            dfs_sol.node_paths.len() <= 45,
            "expected Dijkstra-rewired DFS path to collapse well below explored_configs ({}), got {} ticks",
            dfs_sol.explored_configs,
            dfs_sol.node_paths.len()
        );

        // 2. Anytime LaCAM* must not ping-pong before finding an initial solution
        let mut anytime_solver = LaCAMOverNavGraph::init(nav.clone(), DistanceMetric::Euclidean);
        let anytime_sol = anytime_solver
            .solve_nodes(
                &starts,
                &goals,
                50_000,
                Some(Duration::from_millis(50)),
                None,
                None,
            )
            .expect("anytime LaCAM* should solve 5-agent T-junction without ping-ponging");
        assert_valid_collision_free(&nav, &anytime_sol, &starts, &goals);
        assert!(
            anytime_sol.node_paths.len() <= dfs_sol.node_paths.len(),
            "expected anytime LaCAM* ({} ticks) to be no longer than initial DFS ({} ticks)",
            anytime_sol.node_paths.len(),
            dfs_sol.node_paths.len()
        );
    }
}

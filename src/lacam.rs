use crate::NavGraph;
use ::rand::{SeedableRng, rngs::StdRng, seq::SliceRandom};
use std::{
    cmp::Ordering,
    collections::{BinaryHeap, HashMap, VecDeque},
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

impl WeightedDistanceMatrix {
    /// Computes all-pairs shortest paths using either unweighted BFS (`HopCount`)
    /// or Dijkstra weighted by Euclidean distance between polygon centroids (`Euclidean`).
    pub fn from_nav_graph(nav: &NavGraph, metric: DistanceMetric) -> Self {
        let n = nav.polygons.len();
        let mut matrix = vec![vec![f32::INFINITY; n]; n];

        match metric {
            DistanceMetric::HopCount => {
                let mut q = VecDeque::with_capacity(n);
                for start in 0..n {
                    let row = &mut matrix[start];
                    row[start] = 0.0;
                    q.clear();
                    q.push_back(start);
                    while let Some(u) = q.pop_front() {
                        let next_d = row[u] + 1.0;
                        for &(v, _) in &nav.connections[u] {
                            if row[v].is_infinite() {
                                row[v] = next_d;
                                q.push_back(v);
                            }
                        }
                    }
                }
            }
            DistanceMetric::Euclidean => {
                // Precompute edge lengths
                let adj: Vec<Vec<(usize, f32)>> = (0..n)
                    .map(|u| {
                        let cu = nav.polygons[u].centroid;
                        nav.connections[u]
                            .iter()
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
    pub metric: DistanceMetric,
    rng: StdRng,
}

impl LaCAMOverNavGraph {
    pub fn init(nav_graph: NavGraph, metric: DistanceMetric) -> Self {
        let distance_matrix = WeightedDistanceMatrix::from_nav_graph(&nav_graph, metric);
        Self {
            nav_graph,
            distance_matrix,
            metric,
            rng: StdRng::seed_from_u64(42),
        }
    }

    pub fn set_seed(&mut self, seed: u64) {
        self.rng = StdRng::seed_from_u64(seed);
    }

    /// Solve from continuous `(x, y)` start/goal coordinates, stopping at the first solution.
    pub fn solve(
        &mut self,
        starts: &[(f32, f32)],
        ends: &[(f32, f32)],
        max_iterations: usize,
    ) -> Option<LaCAMSolution> {
        let bitmap = self.nav_graph.build_bitmap_grid(0.5);
        let start_nodes: Option<Vec<usize>> = starts
            .iter()
            .map(|&(x, y)| bitmap.get_polygon_at(x, y, &self.nav_graph))
            .collect();
        let goal_nodes: Option<Vec<usize>> = ends
            .iter()
            .map(|&(x, y)| bitmap.get_polygon_at(x, y, &self.nav_graph))
            .collect();
        self.solve_nodes(&start_nodes?, &goal_nodes?, max_iterations, None)
    }

    /// Anytime LaCAM*: searches up to `time_limit` (or `max_iterations`), continuously
    /// rewiring the configuration graph to minimize total transition cost.
    pub fn solve_anytime(
        &mut self,
        starts: &[(f32, f32)],
        ends: &[(f32, f32)],
        max_iterations: usize,
        time_limit: Duration,
    ) -> Option<LaCAMSolution> {
        let bitmap = self.nav_graph.build_bitmap_grid(0.5);
        let start_nodes: Option<Vec<usize>> = starts
            .iter()
            .map(|&(x, y)| bitmap.get_polygon_at(x, y, &self.nav_graph))
            .collect();
        let goal_nodes: Option<Vec<usize>> = ends
            .iter()
            .map(|&(x, y)| bitmap.get_polygon_at(x, y, &self.nav_graph))
            .collect();
        self.solve_nodes(&start_nodes?, &goal_nodes?, max_iterations, Some(time_limit))
    }

    /// Core LaCAM / LaCAM* solver operating directly on polygon node IDs.
    /// - If `anytime_budget` is `None`: returns immediately upon reaching `goal_nodes` (LaCAM).
    /// - If `anytime_budget` is `Some(dur)`: continues searching and rewiring until `dur` elapses (LaCAM*).
    pub fn solve_nodes(
        &mut self,
        start_nodes: &[usize],
        goal_nodes: &[usize],
        max_iterations: usize,
        anytime_budget: Option<Duration>,
    ) -> Option<LaCAMSolution> {
        let n_agents = start_nodes.len();
        if n_agents == 0 || n_agents != goal_nodes.len() {
            return None;
        }
        let n_verts = self.nav_graph.polygons.len();

        // Sanity check: all goals reachable from starts
        for i in 0..n_agents {
            if self.distance_matrix.dist(start_nodes[i], goal_nodes[i]).is_infinite() {
                return None;
            }
        }

        let start_time = Instant::now();
        let start_q = start_nodes.to_vec();
        let goal_q = goal_nodes.to_vec();

        // Initial priorities: normalized distance + small deterministic tie-breaker
        let max_d = (0..n_agents)
            .map(|i| self.distance_matrix.dist(start_q[i], goal_q[i]))
            .fold(1.0_f32, f32::max);
        let init_priorities: Vec<f32> = (0..n_agents)
            .map(|i| {
                self.distance_matrix.dist(start_q[i], goal_q[i]) / max_d
                    + (i as f32) * 1e-4
            })
            .collect();
        let init_order = sorted_agent_order(&init_priorities);
        let init_h = self.heuristic(&start_q, &goal_q);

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
                let mut candidates = self.candidate_vertices(u, goal_q[agent]);
                // Sort candidates by distance to goal
                candidates.sort_by(|&a, &b| {
                    let da = self.distance_matrix.dist(a, goal_q[agent]);
                    let db = self.distance_matrix.dist(b, goal_q[agent]);
                    da.partial_cmp(&db).unwrap_or(Ordering::Equal)
                });
                for v in candidates {
                    arena[n_idx].tree.push_back(c.extend(agent, v));
                }
            }

            // Generate successor configuration via constrained PIBT
            let q_curr = arena[n_idx].q.clone();
            let order = arena[n_idx].order.clone();
            let Some(q_next) = self.generate_config_pibt(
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
                if anytime_budget.is_some() {
                    if !arena[n_idx].neighbors.contains(&existing_idx) {
                        arena[n_idx].neighbors.push(existing_idx);
                    }
                    // Dijkstra rewiring if a lower-cost path to `existing_idx` is found
                    let new_g = arena[n_idx].g + step_cost;
                    if new_g + 1e-5 < arena[existing_idx].g {
                        arena[existing_idx].parent = Some(n_idx);
                        arena[existing_idx].g = new_g;
                        self.rewire_dijkstra(&mut arena, existing_idx, &goal_q);
                    }
                    // Occasionally re-explore known nodes in LaCAM* for diversity
                    if goal_node_idx.is_none() || arena[existing_idx].g + arena[existing_idx].h < arena[goal_node_idx.unwrap()].g {
                        open.push(existing_idx);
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
            let new_h = self.heuristic(&q_next, &goal_q);
            let new_idx = arena.len();

            arena[n_idx].neighbors.push(new_idx);
            arena.push(HNode {
                q: q_next.clone(),
                parent: Some(n_idx),
                priorities: new_priorities,
                order: new_order,
                tree: VecDeque::from([LNode::root()]),
                g: new_g,
                h: new_h,
                neighbors: Vec::new(),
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

    fn candidate_vertices(&self, u: usize, goal: usize) -> Vec<usize> {
        let mut cands: Vec<usize> = self.nav_graph.connections[u]
            .iter()
            .map(|&(v, _)| v)
            .filter(|&v| !self.distance_matrix.dist(v, goal).is_infinite())
            .collect();
        cands.push(u); // Wait action is always legal in LaCAM
        cands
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

    fn heuristic(&self, q: &[usize], goals: &[usize]) -> f32 {
        q.iter()
            .enumerate()
            .map(|(i, &u)| self.distance_matrix.dist(u, goals[i]))
            .sum()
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

    /// Constrained PIBT successor configuration generator.
    fn generate_config_pibt(
        &mut self,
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
            if occupied_nxt[v].is_some() {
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
                    if !self.pibt_step(a, q_from, goals, &mut q_to, occupied_now, occupied_nxt) {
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

    fn pibt_step(
        &mut self,
        agent: usize,
        q_from: &[usize],
        goals: &[usize],
        q_to: &mut [Option<usize>],
        occupied_now: &[Option<usize>],
        occupied_nxt: &mut [Option<usize>],
    ) -> bool {
        let u = q_from[agent];
        let goal = goals[agent];
        let mut cands = self.candidate_vertices(u, goal);
        cands.shuffle(&mut self.rng);
        cands.sort_by(|&a, &b| {
            let da = self.distance_matrix.dist(a, goal);
            let db = self.distance_matrix.dist(b, goal);
            da.partial_cmp(&db)
                .unwrap_or(Ordering::Equal)
                .then_with(|| {
                    // Tie-break: prefer unoccupied vertices
                    let oa = occupied_now[a].is_some();
                    let ob = occupied_now[b].is_some();
                    oa.cmp(&ob)
                })
        });

        for v in cands {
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
                    if !self.pibt_step(other, q_from, goals, q_to, occupied_now, occupied_nxt) {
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

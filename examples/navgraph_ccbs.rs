use hetpibt::{
    DistanceMetric, GuidePreference, LaCAMOverNavGraph, NavGraph, PIBTOverNavGraph, Polygon,
};
use mapf::{
    algorithm::{
        AStarConnect, SearchStatus,
        path::{DecisionRange, MetaTrajectory},
    },
    domain::{Configurable, Cost},
    graph::{SharedGraph, SimpleGraph, occupancy::Cell},
    motion::{
        BoundingBox, CcbsConstraint, CcbsEnvironment, CircularProfile, Duration,
        DynamicCircularObstacle, DynamicEnvironment, TimePoint, Timed, TravelEffortCost,
        have_conflict,
        r2::{Point, Positioned, WaypointR2},
        se2::{DifferentialDriveLineFollow, GoalSE2, Orientation, StartSE2, WaypointSE2},
        trajectory::TrajectoryIter,
    },
    negotiation::{Agent as RmfAgent, Scenario as RmfScenario, negotiate_focal},
    planner::{Planner, halt::QueueLengthLimit},
    premade::{SippSE2, StateSippSE2},
};
use serde::{Deserialize, Serialize};
use std::{
    cmp::Ordering,
    collections::{BTreeMap, HashMap},
    fs,
    path::{Path, PathBuf},
    sync::Arc,
    time::Instant,
};

type NavMetaTrajectory = MetaTrajectory<WaypointSE2, StateSippSE2<usize>>;

// ---------------------------------------------------------------------------
// Scenario Config Schema (JSON)
// ---------------------------------------------------------------------------

#[derive(Serialize, Deserialize, Clone, Debug)]
struct AgentSpec {
    start_node: usize,
    goal_node: usize,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
struct ScenarioConfig {
    name: String,
    description: String,
    nav_graph: NavGraph,
    agents: Vec<AgentSpec>,
    robot_radius: f64,
    robot_speed: f64,
    robot_spin_deg_per_sec: f64,
    free_space_cell_size: f64,
    max_pibt_ticks: usize,
    max_cbs_nodes: usize,
    negotiate_queue_limit: Option<usize>,
    #[serde(default = "default_focal_weight")]
    negotiate_focal_weight: f64,
}

fn default_focal_weight() -> f64 {
    1.0
}

// ---------------------------------------------------------------------------
// Adapters: NavGraph -> SimpleGraph & NavGraph -> Free-Space Occupancy Scenario
// ---------------------------------------------------------------------------

/// Convert a `hetpibt::NavGraph` into an `open-rmf/mapf` `SimpleGraph<Point, ()>`.
fn nav_graph_to_simple_graph(nav: &NavGraph) -> SimpleGraph<Point, ()> {
    let vertices: Vec<Point> = nav
        .polygons
        .iter()
        .map(|p| Point::new(p.centroid.0 as f64, p.centroid.1 as f64))
        .collect();

    let edges: Vec<Vec<(usize, ())>> = nav
        .connections
        .iter()
        .map(|neighbors| neighbors.iter().map(|&(v, _)| (v, ())).collect())
        .collect();

    SimpleGraph::new(vertices, edges)
}

/// Rasterize the continuous free space of a `NavGraph` (the union of all its polygons)
/// into an `open-rmf/mapf::negotiation::Scenario` occupancy grid for pure free-space CCBS.
fn nav_graph_to_free_space_scenario(cfg: &ScenarioConfig) -> RmfScenario {
    let nav = &cfg.nav_graph;
    let cs = cfg.free_space_cell_size;
    let ((min_x, min_y), (max_x, max_y)) = nav.bounds().expect("NavGraph must be non-empty");

    let bitmap = nav.build_bitmap_grid((cs as f32).min(0.5));

    // Add a 2-cell obstacle border around the bounding box so free-space search stays bounded.
    let pad = 2i64;
    let min_gx = (min_x as f64 / cs).floor() as i64 - pad;
    let max_gx = (max_x as f64 / cs).ceil() as i64 + pad;
    let min_gy = (min_y as f64 / cs).floor() as i64 - pad;
    let max_gy = (max_y as f64 / cs).ceil() as i64 + pad;

    let mut occupancy: HashMap<i64, Vec<i64>> = HashMap::new();
    for gy in min_gy..=max_gy {
        let mut occupied_xs = Vec::new();
        for gx in min_gx..=max_gx {
            let center = Cell::new(gx, gy).center_point(cs);
            let inside_free_space = bitmap
                .get_polygon_at(center.x as f32, center.y as f32, nav)
                .is_some();
            if !inside_free_space {
                occupied_xs.push(gx);
            }
        }
        if !occupied_xs.is_empty() {
            occupancy.insert(gy, occupied_xs);
        }
    }

    let mut agents = BTreeMap::new();
    for (i, spec) in cfg.agents.iter().enumerate() {
        let s = nav.polygons[spec.start_node].centroid;
        let g = nav.polygons[spec.goal_node].centroid;
        let sc = Cell::from_point(Point::new(s.0 as f64, s.1 as f64), cs);
        let gc = Cell::from_point(Point::new(g.0 as f64, g.1 as f64), cs);
        agents.insert(
            format!("agent_{i:02}"),
            RmfAgent {
                start: [sc.x, sc.y],
                yaw: 0.0,
                goal: [gc.x, gc.y],
                radius: cfg.robot_radius,
                speed: cfg.robot_speed,
                spin: cfg.robot_spin_deg_per_sec.to_radians(),
            },
        );
    }

    RmfScenario {
        agents,
        obstacles: vec![],
        occupancy,
        cell_size: cs,
        camera_bounds: None,
    }
}

// ---------------------------------------------------------------------------
// ADG (Action Dependency Graph) Continuous-Time Evaluator for PIBT
// ---------------------------------------------------------------------------

struct PibtEval {
    ticks: usize,
    total_path_length: f64,
    adg_makespan_s: f64,
    adg_soc_s: f64,
    geometric_conflicts: usize,
}

/// Evaluates a discrete PIBT centroid trajectory in continuous time via an Action Dependency Graph:
/// - Each agent traverses its waypoint sequence at `speed`.
/// - Whenever agent B enters a polygon node previously occupied by agent A at an earlier tick,
///   B cannot arrive before A departs (type-2 ADG precedence edge).
/// - Also checks the resulting timed linear segments with `mapf::motion::have_conflict`.
fn evaluate_pibt_adg(
    nav: &NavGraph,
    pibt_traj: &[Vec<(f32, f32)>],
    speed: f64,
    radius: f64,
) -> PibtEval {
    let num_steps = pibt_traj.len();
    let num_agents = pibt_traj[0].len();
    let bitmap = nav.build_bitmap_grid(0.5);

    // Map each (t, agent) -> polygon_id
    let mut node_seq: Vec<Vec<usize>> = vec![vec![0; num_steps]; num_agents];
    for t in 0..num_steps {
        for a in 0..num_agents {
            let (x, y) = pibt_traj[t][a];
            node_seq[a][t] = bitmap
                .get_polygon_at(x, y, nav)
                .unwrap_or_else(|| nav.find_node_at(x, y).unwrap_or(0));
        }
    }

    // Build arrival/departure times via simple iterative relaxation over ADG precedence edges.
    // `arr[a][t]` = time when agent `a` reaches `node_seq[a][t]`.
    let mut arr = vec![vec![0.0_f64; num_steps]; num_agents];

    // Record ordered visits to each polygon node: node -> Vec<(tick, agent)>
    let mut visits: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    for t in 0..num_steps {
        for a in 0..num_agents {
            visits.entry(node_seq[a][t]).or_default().push((t, a));
        }
    }

    // Type-2 precedence edges: if agent `prev_a` is at node `v` at tick `t_prev`,
    // and leaves `v` at tick `t_leave`, then the next agent `next_a` entering `v` at `t_next`
    // must satisfy `arr[next_a][t_next] >= arr[prev_a][t_leave]`.
    let mut prec_edges: Vec<(usize, usize, usize, usize)> = Vec::new();
    for v_visits in visits.values() {
        for w in v_visits.windows(2) {
            let (t_prev, a_prev) = w[0];
            let (t_next, a_next) = w[1];
            if a_prev != a_next {
                // Find the tick when a_prev departs this polygon
                let mut t_leave = t_prev + 1;
                while t_leave < num_steps && node_seq[a_prev][t_leave] == node_seq[a_prev][t_prev] {
                    t_leave += 1;
                }
                let dep_t = t_leave.min(num_steps - 1);
                prec_edges.push((a_prev, dep_t, a_next, t_next));
            }
        }
    }

    // Relax constraints until convergence (DAG, so converges in <= num_steps * num_agents passes)
    for _ in 0..(num_steps * 4) {
        let mut changed = false;
        // Type-1 (same-agent motion duration)
        for a in 0..num_agents {
            for t in 0..(num_steps - 1) {
                let (x0, y0) = pibt_traj[t][a];
                let (x1, y1) = pibt_traj[t + 1][a];
                let dt = ((x1 - x0) as f64).hypot((y1 - y0) as f64) / speed;
                let min_next = arr[a][t] + dt;
                if min_next > arr[a][t + 1] + 1e-9 {
                    arr[a][t + 1] = min_next;
                    changed = true;
                }
            }
        }
        // Type-2 (inter-agent vertex handoff)
        for &(a_prev, t_dep, a_next, t_next) in &prec_edges {
            if arr[a_prev][t_dep] > arr[a_next][t_next] + 1e-9 {
                arr[a_next][t_next] = arr[a_prev][t_dep];
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }

    // Compute per-agent finish time (last tick where position actually changed)
    let mut finish_times = vec![0.0_f64; num_agents];
    let mut total_path_length = 0.0_f64;
    for a in 0..num_agents {
        let mut last_move_t = 0;
        for t in 0..(num_steps - 1) {
            let (x0, y0) = pibt_traj[t][a];
            let (x1, y1) = pibt_traj[t + 1][a];
            let d = ((x1 - x0) as f64).hypot((y1 - y0) as f64);
            if d > 1e-6 {
                total_path_length += d;
                last_move_t = t + 1;
            }
        }
        finish_times[a] = arr[a][last_move_t];
    }

    // Geometric conflict check on the ADG-timed segments using `open-rmf/mapf::motion::have_conflict`
    let profile = CircularProfile::new(radius, 0.0, 0.0).unwrap();
    let conflict_dist_sq = profile.conflict_distance_squared_for(&profile);
    let mut segs: Vec<Vec<(WaypointR2, WaypointR2)>> = vec![Vec::new(); num_agents];
    for a in 0..num_agents {
        for t in 0..(num_steps - 1) {
            let t0 = arr[a][t];
            let t1 = arr[a][t + 1];
            if t1 > t0 + 1e-6 {
                let (x0, y0) = pibt_traj[t][a];
                let (x1, y1) = pibt_traj[t + 1][a];
                segs[a].push((
                    WaypointR2::new(TimePoint::from_secs_f64(t0), x0 as f64, y0 as f64),
                    WaypointR2::new(TimePoint::from_secs_f64(t1), x1 as f64, y1 as f64),
                ));
            }
        }
    }

    let mut geometric_conflicts = 0usize;
    for a in 0..num_agents {
        for b in (a + 1)..num_agents {
            let mut pair_conflicted = false;
            for (a0, a1) in &segs[a] {
                for (b0, b1) in &segs[b] {
                    if a1.time <= b0.time || b1.time <= a0.time {
                        continue;
                    }
                    if have_conflict(
                        (a0, a1),
                        None,
                        &profile,
                        (b0, b1),
                        None,
                        &profile,
                        conflict_dist_sq,
                    ) {
                        pair_conflicted = true;
                        break;
                    }
                }
                if pair_conflicted {
                    break;
                }
            }
            if pair_conflicted {
                geometric_conflicts += 1;
            }
        }
    }

    let adg_makespan_s = finish_times.iter().copied().fold(0.0_f64, f64::max);
    let adg_soc_s: f64 = finish_times.iter().sum();

    PibtEval {
        ticks: num_steps - 1,
        total_path_length,
        adg_makespan_s,
        adg_soc_s,
        geometric_conflicts,
    }
}

// ---------------------------------------------------------------------------
// CCBS Solver over NavGraph (SimpleGraph<Point, ()> + SippSE2)
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Proposal {
    meta: NavMetaTrajectory,
    cost: Cost<f64>,
}

#[derive(Clone)]
struct Conflict {
    agent_a: usize,
    range_a: DecisionRange<StateSippSE2<usize>>,
    agent_b: usize,
    range_b: DecisionRange<StateSippSE2<usize>>,
    time: TimePoint,
}

fn find_spillover_conflict(
    iter_a: TrajectoryIter<WaypointSE2>,
    profile_a: &CircularProfile,
    wp_b: WaypointSE2,
    profile_b: &CircularProfile,
    trailing: bool,
) -> Option<(usize, TimePoint)> {
    let bb_b = BoundingBox::for_point(wp_b.point()).inflated_by(profile_b.footprint_radius());
    let wp_b: WaypointR2 = wp_b.into();
    let conflict_dist_sq = profile_a.conflict_distance_squared_for(profile_b);

    for (i_a, [wp0_a, wp1_a]) in iter_a.pairs().enumerate() {
        let wp0_a: WaypointR2 = wp0_a.into();
        let wp1_a: WaypointR2 = wp1_a.into();

        if trailing {
            if wp1_a.time < wp_b.time {
                continue;
            }
        } else if wp_b.time < wp0_a.time {
            break;
        }

        let (wp0_b, wp1_b) = if trailing {
            (wp_b, wp_b.with_time(wp1_a.time))
        } else {
            (wp_b.with_time(wp0_a.time), wp_b)
        };

        let t = if trailing { wp1_a.time } else { wp0_a.time };
        if have_conflict(
            (&wp0_a, &wp1_a),
            None,
            profile_a,
            (&wp0_b, &wp1_b),
            Some(bb_b),
            profile_b,
            conflict_dist_sq,
        ) {
            return Some((i_a, t));
        }
    }

    None
}

fn find_pair_conflict(
    mt_a: &NavMetaTrajectory,
    profile_a: &CircularProfile,
    mt_b: &NavMetaTrajectory,
    profile_b: &CircularProfile,
) -> Option<(
    DecisionRange<StateSippSE2<usize>>,
    DecisionRange<StateSippSE2<usize>>,
)> {
    let conflict_dist_sq = profile_a.conflict_distance_squared_for(profile_b);
    let mut iter_a = mt_a.trajectory.iter().pairs().enumerate();
    let mut iter_b = mt_b.trajectory.iter().pairs().enumerate();
    let mut next_a = iter_a.next();
    let mut next_b = iter_b.next();
    let mut bb_a = None;
    let mut bb_b = None;

    while let (Some((i_a, [wp0_a, wp1_a])), Some((i_b, [wp0_b, wp1_b]))) = (next_a, next_b) {
        if wp1_a.time <= wp0_b.time {
            bb_a = None;
            next_a = iter_a.next();
            continue;
        }
        if wp1_b.time <= wp0_a.time {
            bb_b = None;
            next_b = iter_b.next();
            continue;
        }

        let wp0_a: WaypointR2 = wp0_a.into();
        let wp1_a: WaypointR2 = wp1_a.into();
        let wp0_b: WaypointR2 = wp0_b.into();
        let wp1_b: WaypointR2 = wp1_b.into();

        if bb_a.is_none() {
            bb_a = Some(BoundingBox::for_line(profile_a, &wp0_a, &wp1_a));
        }
        if bb_b.is_none() {
            bb_b = Some(BoundingBox::for_line(profile_b, &wp0_b, &wp1_b));
        }

        if have_conflict(
            (&wp0_a, &wp1_a),
            bb_a,
            profile_a,
            (&wp0_b, &wp1_b),
            bb_b,
            profile_b,
            conflict_dist_sq,
        ) {
            return Some((mt_a.get_decision_range(i_a), mt_b.get_decision_range(i_b)));
        }

        if wp1_a.time < wp1_b.time {
            bb_a = None;
            next_a = iter_a.next();
        } else {
            bb_b = None;
            next_b = iter_b.next();
        }
    }

    if mt_b.trajectory.finish_motion_time() < mt_a.trajectory.finish_motion_time() {
        let wp_b = *mt_b.trajectory.finish_motion();
        if let Some((i_a, tf)) =
            find_spillover_conflict(mt_a.trajectory.iter(), profile_a, wp_b, profile_b, true)
        {
            return Some((
                mt_a.get_decision_range(i_a),
                DecisionRange::After(mt_b.final_state, tf),
            ));
        }
    } else if mt_a.trajectory.finish_motion_time() < mt_b.trajectory.finish_motion_time() {
        let wp_a = *mt_a.trajectory.finish_motion();
        if let Some((i_b, tf)) =
            find_spillover_conflict(mt_b.trajectory.iter(), profile_b, wp_a, profile_a, true)
        {
            return Some((
                DecisionRange::After(mt_a.final_state, tf),
                mt_b.get_decision_range(i_b),
            ));
        }
    }

    None
}

fn find_earliest_conflict(
    proposals: &HashMap<usize, Proposal>,
    profiles: &[CircularProfile],
) -> Option<Conflict> {
    let mut earliest: Option<Conflict> = None;
    let n = profiles.len();
    for a in 0..n {
        for b in (a + 1)..n {
            if let Some((range_a, range_b)) = find_pair_conflict(
                &proposals[&a].meta,
                &profiles[a],
                &proposals[&b].meta,
                &profiles[b],
            ) {
                let t = range_a
                    .initial_state()
                    .time()
                    .min(range_b.initial_state().time());
                let replace = earliest.as_ref().map_or(true, |c| t < c.time);
                if replace {
                    earliest = Some(Conflict {
                        agent_a: a,
                        range_a,
                        agent_b: b,
                        range_b,
                        time: t,
                    });
                }
            }
        }
    }
    earliest
}

struct CbsNode {
    cost: f64,
    num_conflicts: usize,
    proposals: HashMap<usize, Proposal>,
    environment: CcbsEnvironment<WaypointSE2, usize>,
}

fn count_all_conflicts(
    proposals: &HashMap<usize, Proposal>,
    profiles: &[CircularProfile],
) -> usize {
    let mut count = 0;
    let n = profiles.len();
    for a in 0..n {
        for b in (a + 1)..n {
            if find_pair_conflict(
                &proposals[&a].meta,
                &profiles[a],
                &proposals[&b].meta,
                &profiles[b],
            )
            .is_some()
            {
                count += 1;
            }
        }
    }
    count
}

struct CcbsResult {
    nodes_expanded: usize,
    makespan_s: f64,
    sum_of_costs_s: f64,
    total_path_length: f64,
}

fn solve_ccbs_on_nav_graph(cfg: &ScenarioConfig) -> Option<CcbsResult> {
    let graph = SharedGraph::new(nav_graph_to_simple_graph(&cfg.nav_graph));
    let n_agents = cfg.agents.len();
    let profile = CircularProfile::new(cfg.robot_radius, 0.0, 0.0).ok()?;
    let profiles = vec![profile; n_agents];
    let spin = cfg.robot_spin_deg_per_sec.to_radians();

    let planners: Vec<_> = (0..n_agents)
        .map(|_| {
            let env = Arc::new(CcbsEnvironment::new(Arc::new(DynamicEnvironment::new(
                profile,
            ))));
            let extrapolator = DifferentialDriveLineFollow::new(cfg.robot_speed, spin).unwrap();
            let weight = TravelEffortCost::default();
            Planner::new(AStarConnect(
                SippSE2::new_sipp_se2(graph.clone(), graph.clone(), extrapolator, env, weight)
                    .unwrap(),
            ))
            .with_halting(QueueLengthLimit(Some(20_000)))
        })
        .collect();

    let starts: Vec<StartSE2<usize>> = cfg
        .agents
        .iter()
        .map(|a| StartSE2 {
            time: TimePoint::zero(),
            key: a.start_node,
            orientation: Orientation::from_angle(0.0),
        })
        .collect();
    let goals: Vec<GoalSE2<usize>> = cfg
        .agents
        .iter()
        .map(|a| GoalSE2::new(a.goal_node))
        .collect();

    let mut root_proposals = HashMap::new();
    let mut root_cost = 0.0;
    for i in 0..n_agents {
        let sol = planners[i]
            .plan(starts[i], goals[i])
            .ok()?
            .solve()
            .ok()?
            .solution()?;
        let mt = sol
            .make_trajectory_or_hold(Duration::from_secs(1))
            .ok()?
            .with_indefinite_finish_time(true);
        root_cost += sol.total_cost.0;
        root_proposals.insert(
            i,
            Proposal {
                meta: mt,
                cost: sol.total_cost,
            },
        );
    }

    let base_env = Arc::new(DynamicEnvironment::new(
        CircularProfile::new(0.0, 0.0, 0.0).unwrap(),
    ));
    let root_conflicts = count_all_conflicts(&root_proposals, &profiles);
    let mut open: Vec<CbsNode> = vec![CbsNode {
        cost: root_cost,
        num_conflicts: root_conflicts,
        proposals: root_proposals,
        environment: CcbsEnvironment::new(base_env),
    }];

    let focal_weight = cfg.negotiate_focal_weight.max(1.0);
    let mut nodes_expanded = 0;
    while !open.is_empty() {
        // Focal selection: pick minimum-conflict node within `focal_weight * min_cost`
        let min_cost = open.iter().map(|n| n.cost).fold(f64::INFINITY, f64::min);
        let threshold = min_cost * focal_weight;
        let best_idx = open
            .iter()
            .enumerate()
            .filter(|(_, n)| n.cost <= threshold + 1e-9)
            .min_by(|(_, a), (_, b)| {
                a.num_conflicts
                    .cmp(&b.num_conflicts)
                    .then_with(|| a.cost.partial_cmp(&b.cost).unwrap_or(Ordering::Equal))
            })
            .map(|(idx, _)| idx)
            .unwrap_or(0);
        let node = open.swap_remove(best_idx);

        nodes_expanded += 1;
        if nodes_expanded > cfg.max_cbs_nodes {
            return None;
        }

        let Some(conflict) = find_earliest_conflict(&node.proposals, &profiles) else {
            let trajectories: Vec<&NavMetaTrajectory> =
                (0..n_agents).map(|i| &node.proposals[&i].meta).collect();
            let makespan_s = trajectories
                .iter()
                .map(|mt| mt.trajectory.finish_motion_time().as_secs_f64())
                .fold(0.0_f64, f64::max);
            let sum_of_costs_s: f64 = trajectories
                .iter()
                .map(|mt| mt.trajectory.finish_motion_time().as_secs_f64())
                .sum();
            let total_path_length: f64 = trajectories
                .iter()
                .map(|mt| {
                    mt.trajectory
                        .iter()
                        .pairs()
                        .map(|[a, b]| (b.point() - a.point()).norm())
                        .sum::<f64>()
                })
                .sum();
            return Some(CcbsResult {
                nodes_expanded,
                makespan_s,
                sum_of_costs_s,
                total_path_length,
            });
        };

        let finish_time = node
            .proposals
            .values()
            .map(|p| p.meta.trajectory.finish_motion_time())
            .max()
            .unwrap_or_else(TimePoint::zero);

        for (concede_agent, concede_range, other_agent, other_range) in [
            (
                conflict.agent_a,
                conflict.range_a,
                conflict.agent_b,
                conflict.range_b,
            ),
            (
                conflict.agent_b,
                conflict.range_b,
                conflict.agent_a,
                conflict.range_a,
            ),
        ] {
            let mut env = node.environment.clone();
            let env_constraint = CcbsConstraint {
                obstacle: DynamicCircularObstacle::new(profiles[other_agent]).with_trajectory(
                    Some(
                        node.proposals[&other_agent]
                            .meta
                            .get_trajectory_segment(&other_range),
                    ),
                ),
                mask: other_agent,
            };

            match concede_range {
                DecisionRange::Before(s, _) | DecisionRange::After(s, _) => {
                    env.insert_constraint((s.key.vertex, s.key.vertex), env_constraint);
                }
                DecisionRange::Between(range) => {
                    env.insert_constraint(
                        (range[0].state.key.vertex, range[1].state.key.vertex),
                        env_constraint,
                    );
                }
            }

            env.overlay_profile(profiles[concede_agent]);
            env.set_mask(Some(concede_agent));

            let Ok(mut search) = planners[concede_agent]
                .clone()
                .configure(|cfg| cfg.modify_environment(|_| Ok(env.clone())))
                .unwrap()
                .plan(
                    starts[concede_agent],
                    goals[concede_agent].with_minimum_time(Some(finish_time)),
                )
            else {
                continue;
            };

            let Ok(SearchStatus::Solved(sol)) = search.solve() else {
                continue;
            };

            let Ok(mt) = sol.make_trajectory_or_hold::<WaypointSE2>(Duration::from_secs(1)) else {
                continue;
            };
            let mt = mt.with_indefinite_finish_time(true);

            let mut next_proposals = node.proposals.clone();
            next_proposals.insert(
                concede_agent,
                Proposal {
                    meta: mt,
                    cost: sol.total_cost,
                },
            );
            let next_cost: f64 = next_proposals.values().map(|p| p.cost.0).sum();
            let next_conflicts = count_all_conflicts(&next_proposals, &profiles);

            open.push(CbsNode {
                cost: next_cost,
                num_conflicts: next_conflicts,
                proposals: next_proposals,
                environment: env,
            });
        }
    }

    None
}

// ---------------------------------------------------------------------------
// Scenario Generators (serialized to `scenarios/*.json`)
// ---------------------------------------------------------------------------

fn rotate_point(p: (f32, f32), angle_rad: f32) -> (f32, f32) {
    let (s, c) = angle_rad.sin_cos();
    (p.0 * c - p.1 * s, p.0 * s + p.1 * c)
}

fn add_rotated_rect(
    nav: &mut NavGraph,
    min_x: f32,
    min_y: f32,
    w: f32,
    h: f32,
    angle_rad: f32,
) -> usize {
    let verts = vec![
        rotate_point((min_x, min_y), angle_rad),
        rotate_point((min_x + w, min_y), angle_rad),
        rotate_point((min_x + w, min_y + h), angle_rad),
        rotate_point((min_x, min_y + h), angle_rad),
    ];
    nav.add_node(Polygon::from_vertices(verts))
}

/// 1. 45-degree rotated 2-lane X-junction (28 polygons, 8 agents).
/// Stresses grid rasterization (staircased 45-deg walls) and 8-way central crossing.
fn build_angled_x_junction() -> ScenarioConfig {
    let mut nav = NavGraph::default();
    let s = 1.8_f32; // lane width & segment length (meters)
    let angle = std::f32::consts::FRAC_PI_4; // 45 degrees

    // Grid coordinates (ix, iy) forming a 2-lane cross:
    // Center 2x2: ix in 0..=1, iy in 0..=1
    // 4 arms of length 3: ix in -3..=-1 or 2..=4 (with iy in 0..=1),
    //                     iy in -3..=-1 or 2..=4 (with ix in 0..=1).
    let mut coords = Vec::new();
    for ix in -3..=4 {
        for iy in -3..=4 {
            if (0..=1).contains(&ix) || (0..=1).contains(&iy) {
                coords.push((ix, iy));
            }
        }
    }

    let mut coord_to_id: HashMap<(i32, i32), usize> = HashMap::new();
    for &(ix, iy) in &coords {
        let id = add_rotated_rect(&mut nav, ix as f32 * s, iy as f32 * s, s, s, angle);
        coord_to_id.insert((ix, iy), id);
    }

    for &(ix, iy) in &coords {
        let u = coord_to_id[&(ix, iy)];
        if let Some(&v) = coord_to_id.get(&(ix + 1, iy)) {
            nav.add_edge(u, v, GuidePreference::NONE);
        }
        if let Some(&v) = coord_to_id.get(&(ix, iy + 1)) {
            nav.add_edge(u, v, GuidePreference::NONE);
        }
    }

    let id = |ix: i32, iy: i32| coord_to_id[&(ix, iy)];
    let agents = vec![
        // West arm -> East arm
        AgentSpec { start_node: id(-3, 0), goal_node: id(4, 1) },
        AgentSpec { start_node: id(-3, 1), goal_node: id(4, 0) },
        // East arm -> West arm
        AgentSpec { start_node: id(4, 0), goal_node: id(-3, 1) },
        AgentSpec { start_node: id(4, 1), goal_node: id(-3, 0) },
        // South arm -> North arm
        AgentSpec { start_node: id(0, -3), goal_node: id(1, 4) },
        AgentSpec { start_node: id(1, -3), goal_node: id(0, 4) },
        // North arm -> South arm
        AgentSpec { start_node: id(0, 4), goal_node: id(1, -3) },
        AgentSpec { start_node: id(1, 4), goal_node: id(0, -3) },
    ];

    ScenarioConfig {
        name: "angled_x_junction".into(),
        description: "45-deg rotated 2-lane X-junction (28 polygons, 8 agents swapping diagonally)".into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 0.5,
        max_pibt_ticks: 120,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        negotiate_focal_weight: 1.2,
    }
}

/// 2. Hop-Count Trap: short 12m corridor (many small polygons) vs. long 36m detour (3 giant polygons).
/// Exposes unweighted BFS routing in PIBTOverNavGraph vs metric-aware CCBS & free-space negotiate.
fn build_hop_count_trap() -> ScenarioConfig {
    let mut nav = NavGraph::default();

    // West 2x2 staging area: x in [0, 4], y in [0, 4]
    let w00 = nav.add_rectangle(0.0, 0.0, 2.0, 2.0);
    let w01 = nav.add_rectangle(0.0, 2.0, 2.0, 2.0);
    let w10 = nav.add_rectangle(2.0, 0.0, 2.0, 2.0);
    let w11 = nav.add_rectangle(2.0, 2.0, 2.0, 2.0);
    nav.add_edge(w00, w01, GuidePreference::NONE);
    nav.add_edge(w10, w11, GuidePreference::NONE);
    nav.add_edge(w00, w10, GuidePreference::NONE);
    nav.add_edge(w01, w11, GuidePreference::NONE);

    // Lower straight corridor: 6 columns x 2 lanes of 2.0x2.0 polygons (x in [4, 16], y in [0, 4])
    let mut low = vec![[0usize; 2]; 6];
    for col in 0..6 {
        let x = 4.0 + col as f32 * 2.0;
        low[col][0] = nav.add_rectangle(x, 0.0, 2.0, 2.0);
        low[col][1] = nav.add_rectangle(x, 2.0, 2.0, 2.0);
        nav.add_edge(low[col][0], low[col][1], GuidePreference::NONE);
        if col > 0 {
            nav.add_edge(low[col - 1][0], low[col][0], GuidePreference::NONE);
            nav.add_edge(low[col - 1][1], low[col][1], GuidePreference::NONE);
        }
    }
    nav.add_edge(w10, low[0][0], GuidePreference::NONE);
    nav.add_edge(w11, low[0][1], GuidePreference::NONE);

    // East 2x2 staging area: x in [16, 20], y in [0, 4]
    let e00 = nav.add_rectangle(16.0, 0.0, 2.0, 2.0);
    let e01 = nav.add_rectangle(16.0, 2.0, 2.0, 2.0);
    let e10 = nav.add_rectangle(18.0, 0.0, 2.0, 2.0);
    let e11 = nav.add_rectangle(18.0, 2.0, 2.0, 2.0);
    nav.add_edge(e00, e01, GuidePreference::NONE);
    nav.add_edge(e10, e11, GuidePreference::NONE);
    nav.add_edge(e00, e10, GuidePreference::NONE);
    nav.add_edge(e01, e11, GuidePreference::NONE);
    nav.add_edge(low[5][0], e00, GuidePreference::NONE);
    nav.add_edge(low[5][1], e01, GuidePreference::NONE);

    // Upper "Hop-Count Trap" detour: only 3 huge polygons (~36m long, 4 hops vs 7 hops!)
    let u_left = nav.add_rectangle(2.0, 4.0, 2.0, 10.0);
    let u_top = nav.add_rectangle(2.0, 14.0, 16.0, 2.0);
    let u_right = nav.add_rectangle(16.0, 4.0, 2.0, 10.0);
    nav.add_edge(w11, u_left, GuidePreference::NONE);
    nav.add_edge(u_left, u_top, GuidePreference::NONE);
    nav.add_edge(u_top, u_right, GuidePreference::NONE);
    nav.add_edge(u_right, e01, GuidePreference::NONE);

    let agents = vec![
        AgentSpec { start_node: w00, goal_node: e11 },
        AgentSpec { start_node: w01, goal_node: e10 },
        AgentSpec { start_node: w10, goal_node: e01 },
        AgentSpec { start_node: w11, goal_node: e00 },
        AgentSpec { start_node: e00, goal_node: w11 },
        AgentSpec { start_node: e01, goal_node: w10 },
        AgentSpec { start_node: e10, goal_node: w01 },
        AgentSpec { start_node: e11, goal_node: w00 },
    ];

    ScenarioConfig {
        name: "hop_count_trap".into(),
        description: "8-agent East-West swap: 7-hop 12m corridor vs 4-hop 36m giant-polygon loop".into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_pibt_ticks: 120,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        negotiate_focal_weight: 1.2,
    }
}

/// 3. Scaled 3x11 Highway with 12 Drop-off Bays (45 polygons, 12 agents).
/// Heavy opposing bay-swap congestion that taxes CBS branching.
fn build_highway_12_agents() -> ScenarioConfig {
    let mut nav = NavGraph::default();
    let grid_size = 2.0_f32;
    let width = 3;
    let height = 11;
    let lane_widths = [1.3 * grid_size, grid_size, 1.3 * grid_size];
    let lane_x = [0.0, lane_widths[0], lane_widths[0] + lane_widths[1]];
    let total_w: f32 = lane_widths.iter().sum();

    for i in 0..width {
        for j in 0..height {
            nav.add_rectangle(lane_x[i], j as f32 * grid_size, lane_widths[i], grid_size);
        }
    }
    let node_id = |i: usize, j: usize| i * height + j;
    for i in 0..width {
        for j in 0..height {
            let u = node_id(i, j);
            if i + 1 < width {
                nav.add_edge(u, node_id(i + 1, j), GuidePreference::NONE);
            }
            if j + 1 < height {
                nav.add_edge(u, node_id(i, j + 1), GuidePreference::NONE);
            }
        }
    }

    let bay_rows = [0usize, 2, 4, 6, 8, 10];
    let bay_w = 1.5 * grid_size;
    let bay_h = 1.0 * grid_size;
    let mut left_bays = Vec::new();
    let mut right_bays = Vec::new();
    for &j in &bay_rows {
        let y = j as f32 * grid_size;
        let lb = nav.add_rectangle(-bay_w, y, bay_w, bay_h);
        nav.add_edge(lb, node_id(0, j), GuidePreference::NONE);
        left_bays.push(lb);

        let rb = nav.add_rectangle(total_w, y, bay_w, bay_h);
        nav.add_edge(rb, node_id(2, j), GuidePreference::NONE);
        right_bays.push(rb);
    }

    let mut agents = Vec::new();
    let m = bay_rows.len();
    for k in 0..m {
        agents.push(AgentSpec {
            start_node: left_bays[k],
            goal_node: right_bays[m - 1 - k],
        });
    }
    for k in 0..m {
        agents.push(AgentSpec {
            start_node: right_bays[k],
            goal_node: left_bays[m - 1 - k],
        });
    }

    ScenarioConfig {
        name: "highway_12_agents".into(),
        description: "3x11 variable-width highway with 12 drop-off bays (45 polygons, 12 agents)".into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_pibt_ticks: 150,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        negotiate_focal_weight: 1.2,
    }
}

/// 4. Irregular Multi-Room Building with Triangular Atrium & Service Loop (19 polygons, 8 agents).
/// Highlights 1-robot-per-big-hall mutex (NavGraph) vs multi-robot room sharing (Free-Space CCBS).
fn build_multi_room_loop() -> ScenarioConfig {
    let mut nav = NavGraph::default();

    // Central Large Hall: [6, 14] x [4, 10] (8m x 6m)
    let hall = nav.add_rectangle(6.0, 4.0, 8.0, 6.0);

    // West Corridor & 2 West Rooms
    let w_corr = nav.add_rectangle(4.0, 6.0, 2.0, 2.0);
    let w_north = nav.add_rectangle(0.0, 7.0, 4.0, 3.0);
    let w_south = nav.add_rectangle(0.0, 4.0, 4.0, 3.0);
    nav.add_edge(hall, w_corr, GuidePreference::NONE);
    nav.add_edge(w_corr, w_north, GuidePreference::NONE);
    nav.add_edge(w_corr, w_south, GuidePreference::NONE);
    nav.add_edge(w_north, w_south, GuidePreference::NONE);

    // East Corridor & 2 East Rooms
    let e_corr = nav.add_rectangle(14.0, 6.0, 2.0, 2.0);
    let e_north = nav.add_rectangle(16.0, 7.0, 4.0, 3.0);
    let e_south = nav.add_rectangle(16.0, 4.0, 4.0, 3.0);
    nav.add_edge(hall, e_corr, GuidePreference::NONE);
    nav.add_edge(e_corr, e_north, GuidePreference::NONE);
    nav.add_edge(e_corr, e_south, GuidePreference::NONE);
    nav.add_edge(e_north, e_south, GuidePreference::NONE);

    // North Corridor & 2 North Offices
    let n_corr = nav.add_rectangle(9.0, 10.0, 2.0, 2.0);
    let n_west = nav.add_rectangle(6.0, 12.0, 4.0, 3.0);
    let n_east = nav.add_rectangle(10.0, 12.0, 4.0, 3.0);
    nav.add_edge(hall, n_corr, GuidePreference::NONE);
    nav.add_edge(n_corr, n_west, GuidePreference::NONE);
    nav.add_edge(n_corr, n_east, GuidePreference::NONE);
    nav.add_edge(n_west, n_east, GuidePreference::NONE);

    // Service loop connecting West <-> North <-> East around the Central Hall
    let nw_loop1 = nav.add_rectangle(0.0, 10.0, 2.0, 4.0);
    let nw_loop2 = nav.add_rectangle(2.0, 12.0, 4.0, 2.0);
    nav.add_edge(w_north, nw_loop1, GuidePreference::NONE);
    nav.add_edge(nw_loop1, nw_loop2, GuidePreference::NONE);
    nav.add_edge(nw_loop2, n_west, GuidePreference::NONE);

    let ne_loop1 = nav.add_rectangle(18.0, 10.0, 2.0, 4.0);
    let ne_loop2 = nav.add_rectangle(14.0, 12.0, 4.0, 2.0);
    nav.add_edge(e_north, ne_loop1, GuidePreference::NONE);
    nav.add_edge(ne_loop1, ne_loop2, GuidePreference::NONE);
    nav.add_edge(ne_loop2, n_east, GuidePreference::NONE);

    // South Triangular Atrium (split into 2 adjacent triangles/bays) + South Loop
    let s_tri_w = nav.add_polygon_from_vertices(vec![(6.0, 4.0), (10.0, 4.0), (10.0, 0.0)]);
    let s_tri_e = nav.add_polygon_from_vertices(vec![(10.0, 4.0), (14.0, 4.0), (10.0, 0.0)]);
    nav.add_edge(hall, s_tri_w, GuidePreference::NONE);
    nav.add_edge(hall, s_tri_e, GuidePreference::NONE);
    nav.add_edge(s_tri_w, s_tri_e, GuidePreference::NONE);

    // South-West and South-East return corridors (creates lower loops too)
    let sw_corr = nav.add_rectangle(2.0, 2.0, 6.0, 2.0);
    let se_corr = nav.add_rectangle(12.0, 2.0, 6.0, 2.0);
    nav.add_edge(w_south, sw_corr, GuidePreference::NONE);
    nav.add_edge(sw_corr, s_tri_w, GuidePreference::NONE);
    nav.add_edge(e_south, se_corr, GuidePreference::NONE);
    nav.add_edge(se_corr, s_tri_e, GuidePreference::NONE);

    let agents = vec![
        AgentSpec { start_node: w_north, goal_node: e_south },
        AgentSpec { start_node: w_south, goal_node: e_north },
        AgentSpec { start_node: e_north, goal_node: w_south },
        AgentSpec { start_node: e_south, goal_node: w_north },
        AgentSpec { start_node: n_west, goal_node: s_tri_e },
        AgentSpec { start_node: n_east, goal_node: s_tri_w },
        AgentSpec { start_node: s_tri_w, goal_node: n_east },
        AgentSpec { start_node: s_tri_e, goal_node: n_west },
    ];

    ScenarioConfig {
        name: "multi_room_loop".into(),
        description: "Irregular multi-room building with 8x6m central hall, triangular atrium, and service loops (19 polygons, 8 agents)".into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_pibt_ticks: 120,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        negotiate_focal_weight: 1.2,
    }
}

fn generate_default_scenarios(dir: &Path) {
    fs::create_dir_all(dir).expect("failed to create scenarios dir");
    let scenarios = vec![
        build_angled_x_junction(),
        build_hop_count_trap(),
        build_highway_12_agents(),
        build_multi_room_loop(),
    ];
    for sc in scenarios {
        let path = dir.join(format!("{}.json", sc.name));
        let json = serde_json::to_string_pretty(&sc).expect("serialize scenario");
        fs::write(&path, json).expect("write scenario file");
        println!("Wrote {}", path.display());
    }
}

// ---------------------------------------------------------------------------
// Runner & Summary Table
// ---------------------------------------------------------------------------

struct Row {
    scenario: String,
    solver: String,
    status: String,
    time_ms: f64,
    makespan_s: String,
    soc_s: String,
    path_len_m: String,
    notes: String,
}

fn run_scenario(cfg: &ScenarioConfig) -> Vec<Row> {
    println!("\n======================================================================");
    println!(
        "Scenario: {} ({} polygons, {} agents)",
        cfg.name,
        cfg.nav_graph.polygons.len(),
        cfg.agents.len()
    );
    println!("  {}", cfg.description);
    println!("======================================================================");

    let mut rows = Vec::new();

    // 1. PIBTOverNavGraph + ADG continuous-time evaluation
    let starts: Vec<(f32, f32)> = cfg
        .agents
        .iter()
        .map(|a| cfg.nav_graph.polygons[a.start_node].centroid)
        .collect();
    let ends: Vec<(f32, f32)> = cfg
        .agents
        .iter()
        .map(|a| cfg.nav_graph.polygons[a.goal_node].centroid)
        .collect();

    let t0 = Instant::now();
    let mut pibt = PIBTOverNavGraph::init(cfg.nav_graph.clone());
    let pibt_traj = pibt
        .solve(starts, ends, cfg.max_pibt_ticks)
        .unwrap_or_default();
    let pibt_ms = t0.elapsed().as_secs_f64() * 1e3;

    if pibt_traj.is_empty() {
        println!("  [PIBTOverNavGraph]   FAILED in {:.2} ms", pibt_ms);
        rows.push(Row {
            scenario: cfg.name.clone(),
            solver: "PIBTOverNavGraph".into(),
            status: "FAIL".into(),
            time_ms: pibt_ms,
            makespan_s: "-".into(),
            soc_s: "-".into(),
            path_len_m: "-".into(),
            notes: format!("max_ticks={}", cfg.max_pibt_ticks),
        });
    } else {
        let eval = evaluate_pibt_adg(&cfg.nav_graph, &pibt_traj, cfg.robot_speed, cfg.robot_radius);
        println!(
            "  [PIBTOverNavGraph]   OK in {:.3} ms | ticks={} | ADG makespan={:.2}s | ADG soc={:.2}s | len={:.2}m | geom_conflicts={}",
            pibt_ms,
            eval.ticks,
            eval.adg_makespan_s,
            eval.adg_soc_s,
            eval.total_path_length,
            eval.geometric_conflicts
        );
        rows.push(Row {
            scenario: cfg.name.clone(),
            solver: "PIBTOverNavGraph".into(),
            status: "OK".into(),
            time_ms: pibt_ms,
            makespan_s: format!("{:.2}", eval.adg_makespan_s),
            soc_s: format!("{:.2}", eval.adg_soc_s),
            path_len_m: format!("{:.2}", eval.total_path_length),
            notes: format!("ticks={}, geom_conf={}", eval.ticks, eval.geometric_conflicts),
        });
    }

    // 1b. LaCAMOverNavGraph (Euclidean Dijkstra, first solution)
    let start_nodes: Vec<usize> = cfg.agents.iter().map(|a| a.start_node).collect();
    let goal_nodes: Vec<usize> = cfg.agents.iter().map(|a| a.goal_node).collect();

    let t_lacam = Instant::now();
    let mut lacam = LaCAMOverNavGraph::init(cfg.nav_graph.clone(), DistanceMetric::Euclidean);
    let lacam_sol = lacam.solve_nodes(&start_nodes, &goal_nodes, 200_000, None, None, None);
    let lacam_ms = t_lacam.elapsed().as_secs_f64() * 1e3;

    match lacam_sol {
        Some(sol) => {
            let eval = evaluate_pibt_adg(
                &cfg.nav_graph,
                &sol.trajectories,
                cfg.robot_speed,
                cfg.robot_radius,
            );
            println!(
                "  [LaCAM (Euclidean)]  OK in {:.3} ms | ticks={} | iters={} | ADG makespan={:.2}s | ADG soc={:.2}s | len={:.2}m | geom_conflicts={}",
                lacam_ms,
                eval.ticks,
                sol.iterations,
                eval.adg_makespan_s,
                eval.adg_soc_s,
                eval.total_path_length,
                eval.geometric_conflicts
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "LaCAM (Euclid)".into(),
                status: "OK".into(),
                time_ms: lacam_ms,
                makespan_s: format!("{:.2}", eval.adg_makespan_s),
                soc_s: format!("{:.2}", eval.adg_soc_s),
                path_len_m: format!("{:.2}", eval.total_path_length),
                notes: format!(
                    "ticks={}, iters={}, gconf={}",
                    eval.ticks, sol.iterations, eval.geometric_conflicts
                ),
            });
        }
        None => {
            println!("  [LaCAM (Euclidean)]  FAIL in {:.2} ms", lacam_ms);
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "LaCAM (Euclid)".into(),
                status: "FAIL".into(),
                time_ms: lacam_ms,
                makespan_s: "-".into(),
                soc_s: "-".into(),
                path_len_m: "-".into(),
                notes: "max_iters=200k".into(),
            });
        }
    }

    // 1c. LaCAM* (Euclidean Dijkstra, 10ms anytime budget)
    let t_lacam_star = Instant::now();
    let mut lacam_star = LaCAMOverNavGraph::init(cfg.nav_graph.clone(), DistanceMetric::Euclidean);
    let lacam_star_sol = lacam_star.solve_nodes(
        &start_nodes,
        &goal_nodes,
        200_000,
        Some(std::time::Duration::from_millis(10)),
        None,
        None,
    );
    let lacam_star_ms = t_lacam_star.elapsed().as_secs_f64() * 1e3;

    match lacam_star_sol {
        Some(sol) => {
            let eval = evaluate_pibt_adg(
                &cfg.nav_graph,
                &sol.trajectories,
                cfg.robot_speed,
                cfg.robot_radius,
            );
            println!(
                "  [LaCAM* (10ms)]      OK in {:.3} ms | ticks={} | iters={} | ADG makespan={:.2}s | ADG soc={:.2}s | len={:.2}m | geom_conflicts={}",
                lacam_star_ms,
                eval.ticks,
                sol.iterations,
                eval.adg_makespan_s,
                eval.adg_soc_s,
                eval.total_path_length,
                eval.geometric_conflicts
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "LaCAM* (10ms)".into(),
                status: "OK".into(),
                time_ms: lacam_star_ms,
                makespan_s: format!("{:.2}", eval.adg_makespan_s),
                soc_s: format!("{:.2}", eval.adg_soc_s),
                path_len_m: format!("{:.2}", eval.total_path_length),
                notes: format!(
                    "ticks={}, iters={}, gconf={}",
                    eval.ticks, sol.iterations, eval.geometric_conflicts
                ),
            });
        }
        None => {
            println!("  [LaCAM* (10ms)]      FAIL in {:.2} ms", lacam_star_ms);
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "LaCAM* (10ms)".into(),
                status: "FAIL".into(),
                time_ms: lacam_star_ms,
                makespan_s: "-".into(),
                soc_s: "-".into(),
                path_len_m: "-".into(),
                notes: "max_iters=200k".into(),
            });
        }
    }

    // 2. NavGraph CCBS (open-rmf/mapf SippSE2 on SimpleGraph)
    let t1 = Instant::now();
    let ccbs = solve_ccbs_on_nav_graph(cfg);
    let ccbs_ms = t1.elapsed().as_secs_f64() * 1e3;
    match ccbs {
        Some(res) => {
            println!(
                "  [NavGraph CCBS]      OK in {:.2} ms | cbs_nodes={} | makespan={:.2}s | soc={:.2}s | len={:.2}m",
                ccbs_ms, res.nodes_expanded, res.makespan_s, res.sum_of_costs_s, res.total_path_length
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "NavGraph CCBS".into(),
                status: "OK".into(),
                time_ms: ccbs_ms,
                makespan_s: format!("{:.2}", res.makespan_s),
                soc_s: format!("{:.2}", res.sum_of_costs_s),
                path_len_m: format!("{:.2}", res.total_path_length),
                notes: format!("nodes={}", res.nodes_expanded),
            });
        }
        None => {
            println!(
                "  [NavGraph CCBS]      FAIL/LIMIT in {:.2} ms (limit={} nodes)",
                ccbs_ms, cfg.max_cbs_nodes
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "NavGraph CCBS".into(),
                status: "LIMIT".into(),
                time_ms: ccbs_ms,
                makespan_s: "-".into(),
                soc_s: "-".into(),
                path_len_m: "-".into(),
                notes: format!(">{} nodes", cfg.max_cbs_nodes),
            });
        }
    }

    // 3. Free-Space CCBS via open-rmf/mapf::negotiation::negotiate_focal
    let rmf_scen = nav_graph_to_free_space_scenario(cfg);
    let t2 = Instant::now();
    let neg_res = negotiate_focal(
        &rmf_scen,
        cfg.negotiate_queue_limit,
        cfg.negotiate_focal_weight,
    );
    let neg_ms = t2.elapsed().as_secs_f64() * 1e3;

    match neg_res {
        Ok((sol_node, arena, _name_map)) => {
            let makespan_s = sol_node
                .proposals
                .values()
                .map(|p| p.meta.trajectory.finish_motion_time().as_secs_f64())
                .fold(0.0_f64, f64::max);
            let soc_s: f64 = sol_node
                .proposals
                .values()
                .map(|p| p.meta.trajectory.finish_motion_time().as_secs_f64())
                .sum();
            let path_len: f64 = sol_node
                .proposals
                .values()
                .map(|p| {
                    p.meta
                        .trajectory
                        .iter()
                        .pairs()
                        .map(|[a, b]| (b.point() - a.point()).norm())
                        .sum::<f64>()
                })
                .sum();
            println!(
                "  [Free-Space CCBS]    OK in {:.2} ms | arena={} | makespan={:.2}s | soc={:.2}s | len={:.2}m (cell={:.2}m)",
                neg_ms,
                arena.len(),
                makespan_s,
                soc_s,
                path_len,
                cfg.free_space_cell_size
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "Free-Space CCBS".into(),
                status: "OK".into(),
                time_ms: neg_ms,
                makespan_s: format!("{:.2}", makespan_s),
                soc_s: format!("{:.2}", soc_s),
                path_len_m: format!("{:.2}", path_len),
                notes: format!("cell={}m, arena={}", cfg.free_space_cell_size, arena.len()),
            });
        }
        Err(e) => {
            let err_short = match &e {
                mapf::negotiation::NegotiationError::ConflictingEndpoints(_) => "ConflictingEndpoints",
                mapf::negotiation::NegotiationError::PlanningImpossible(_) => "PlanningImpossible",
                mapf::negotiation::NegotiationError::PlanningFailed(_) => "PlanningFailed",
            };
            println!(
                "  [Free-Space CCBS]    FAIL ({}) in {:.2} ms (cell={:.2}m)",
                err_short, neg_ms, cfg.free_space_cell_size
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "Free-Space CCBS".into(),
                status: "FAIL".into(),
                time_ms: neg_ms,
                makespan_s: "-".into(),
                soc_s: "-".into(),
                path_len_m: "-".into(),
                notes: format!("{} (cell={}m)", err_short, cfg.free_space_cell_size),
            });
        }
    }

    rows
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let default_dir = PathBuf::from("scenarios");

    if args.iter().any(|a| a == "--generate-scenarios") {
        generate_default_scenarios(&default_dir);
        return;
    }

    let paths: Vec<PathBuf> = if args.is_empty() {
        if !default_dir.exists() {
            generate_default_scenarios(&default_dir);
        }
        let mut entries: Vec<PathBuf> = fs::read_dir(&default_dir)
            .expect("read scenarios dir")
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("json"))
            .collect();
        entries.sort();
        entries
    } else {
        args.into_iter().map(PathBuf::from).collect()
    };

    let mut all_rows = Vec::new();
    for path in paths {
        let data = fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("Failed to read {}: {}", path.display(), e));
        let cfg: ScenarioConfig = serde_json::from_str(&data)
            .unwrap_or_else(|e| panic!("Failed to parse {}: {}", path.display(), e));
        all_rows.extend(run_scenario(&cfg));
    }

    println!("\n========================== SUMMARY ==========================");
    println!(
        "{:<20} | {:<17} | {:<6} | {:>10} | {:>9} | {:>8} | {:>8} | {}",
        "Scenario", "Solver", "Status", "Time (ms)", "Makespan", "SOC (s)", "Len (m)", "Notes"
    );
    println!("{}", "-".repeat(110));
    for r in all_rows {
        println!(
            "{:<20} | {:<17} | {:<6} | {:>10.3} | {:>9} | {:>8} | {:>8} | {}",
            r.scenario, r.solver, r.status, r.time_ms, r.makespan_s, r.soc_s, r.path_len_m, r.notes
        );
    }
}

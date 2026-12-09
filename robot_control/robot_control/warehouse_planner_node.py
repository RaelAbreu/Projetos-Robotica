#!/usr/bin/env python3
"""Servidor de habilidades da Behavior Tree (task_planner.xml) para a Prova 04.

Expõe o servico /warehouse_bt/step (BtStep) consumido pelo executor BehaviorTree.CPP v3
(warehouse_task_bt/bt_executor), mantendo Programacao Dinamica otima, seguranca no
costmap, reacao instantanea ao evento dinamico e reinicio via /warehouse_planner/restart_mission.
"""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from warehouse_task_bt.srv import BtStep

BT_FAILURE = 0
BT_SUCCESS = 1
BT_RUNNING = 2


def quaternion_from_yaw(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def solve_optimal_task_order(tasks, completed_ids, stations, start_xy):
    """Programacao dinamica exata para menor rota euclidiana respeitando depends_on."""
    table = {t['id']: t for t in tasks}
    pending = frozenset(tid for tid in table if tid not in completed_ids)
    if not pending:
        return []

    memo = {}

    def solve(remaining, last_xy):
        key = (remaining, round(last_xy[0], 4), round(last_xy[1], 4))
        if key in memo:
            return memo[key]
        if not remaining:
            return (0.0, [])

        already_picked = set(pending) - set(remaining)
        done = set(completed_ids) | already_picked

        best_cost = float('inf')
        best_order = []
        for tid in sorted(remaining):
            task = table[tid]
            if not set(task.get('depends_on', [])).issubset(done):
                continue
            st = stations[task['station']]
            px, py = float(st['x']), float(st['y'])
            leg = math.hypot(px - last_xy[0], py - last_xy[1])
            rest_cost, rest_order = solve(frozenset(set(remaining) - {tid}), (px, py))
            total = leg + rest_cost
            if total < best_cost:
                best_cost = total
                best_order = [tid] + rest_order

        memo[key] = (best_cost, best_order)
        return memo[key]

    _, optimal_order = solve(pending, start_xy)
    return optimal_order


class WarehousePlannerNode(Node):
    def __init__(self):
        super().__init__('warehouse_planner')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'chassis')
        self.declare_parameter('arrival_tolerance', 0.65)
        self.declare_parameter('robot_name', 'my_robot')
        self.declare_parameter('home_x', 0.0)
        self.declare_parameter('home_y', 0.0)
        self.declare_parameter('home_yaw', 0.0)

        self.robot_name = str(self.get_parameter('robot_name').value)
        self.home_pose = (
            float(self.get_parameter('home_x').value),
            float(self.get_parameter('home_y').value),
            float(self.get_parameter('home_yaw').value),
        )
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.arrival_tolerance = float(self.get_parameter('arrival_tolerance').value)

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(String, '/challenge04/commands', 20)
        self.create_subscription(String, '/challenge04/mission', self.on_mission, latched)
        self.create_subscription(String, '/challenge04/events', self.on_event, 50)
        self.create_subscription(String, '/challenge04/score', self.on_score, latched)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, 5)

        self.start_cli = self.create_client(Trigger, '/challenge04/start')
        self.get_task_cli = self.create_client(Trigger, '/challenge04/get_task')
        self.clear_global_cli = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.clear_local_cli = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.nav_cli = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Servicos de reinicio e interface com BehaviorTree.CPP
        self.reset_cli = self.create_client(Trigger, '/challenge04/reset')
        self.set_entity_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_service(Trigger, '/warehouse_planner/restart_mission', self.on_restart_request)
        self.create_service(BtStep, '/warehouse_bt/step', self.on_bt_step)

        # Estado compartilhado entre callbacks ROS e folhas da Behavior Tree
        self.mission = None
        self.costmap = None
        self.last_score = None
        self.challenge_started = False
        self.challenge_finished = False

        self.ready_since = None
        self.last_start_sent_at = 0.0
        self.last_cmd_sent_at = 0.0

        self.active_plan_order = []
        self.current_task_id = None
        self.current_station = None
        self.last_arrived_station = None
        self.nav_retries = 0

        self.dynamic_replan_needed = False
        self.plan_accepted_phase = None
        self.replan_acked = False
        self.plan_step_stage = None
        self.get_task_future = None

        self.nav_send_future = None
        self.nav_goal_handle = None
        self.nav_result_future = None
        self.wait_arrived_t0 = 0.0
        self.standby_sent = False

        self.complete_done = False
        self.complete_failed = False
        self.complete_t0 = 0.0

        self.restart_requested = False
        self.restart_phase = None
        self.restart_t0 = 0.0
        self.restart_future = None
        self.restart_pose_pubs = 0

        self.get_logger().info(
            f'WarehousePlanner BT Skills pronto (auto_start={self.auto_start}) em /warehouse_bt/step.'
        )

    # ------------------------------------------------------------------
    # Utilitarios ROS / Costmap / DP
    # ------------------------------------------------------------------
    def send_command(self, payload: dict):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.cmd_pub.publish(msg)
        self.last_cmd_sent_at = time.monotonic()
        self.get_logger().info(f'[CMD] {msg.data}')

    def get_robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
            return (
                float(tf.transform.translation.x),
                float(tf.transform.translation.y),
            )
        except TransformException:
            return None

    def cancel_active_nav(self):
        if self.nav_send_future is not None:
            fut = self.nav_send_future
            self.nav_send_future = None
            if fut.done():
                gh = fut.result()
                if gh is not None and gh.accepted:
                    try:
                        gh.cancel_goal_async()
                    except Exception:
                        pass
            else:
                def _cancel_when_ready(done_fut):
                    try:
                        gh = done_fut.result()
                        if gh is not None and gh.accepted:
                            gh.cancel_goal_async()
                    except Exception:
                        pass
                fut.add_done_callback(_cancel_when_ready)
        if self.nav_goal_handle is not None:
            try:
                self.nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
        self.nav_goal_handle = None
        self.nav_result_future = None

    def clear_costmaps(self):
        for cli in (self.clear_local_cli, self.clear_global_cli):
            if cli.service_is_ready():
                cli.call_async(ClearEntireCostmap.Request())

    def costmap_cost_at(self, x: float, y: float):
        cm = self.costmap
        if cm is None or cm.info.resolution <= 0.0:
            return 0
        gx = int((x - cm.info.origin.position.x) / cm.info.resolution)
        gy = int((y - cm.info.origin.position.y) / cm.info.resolution)
        if gx < 0 or gy < 0 or gx >= cm.info.width or gy >= cm.info.height:
            return 100
        val = cm.data[gy * cm.info.width + gx]
        return 0 if val < 0 else int(val)

    def select_safe_goal(self, sx: float, sy: float, strict_center: bool = False):
        if strict_center or self.costmap is None:
            return (sx, sy)
        base_cost = self.costmap_cost_at(sx, sy)
        if base_cost < 90:
            return (sx, sy)

        best_pt = (sx, sy)
        best_score = float('inf')
        max_r = min(0.42, max(0.15, self.arrival_tolerance - 0.20))
        for r_idx in range(1, 9):
            r = max_r * (r_idx / 8.0)
            for a_idx in range(24):
                ang = 2.0 * math.pi * a_idx / 24.0
                cx = sx + r * math.cos(ang)
                cy = sy + r * math.sin(ang)
                c = self.costmap_cost_at(cx, cy)
                if c < 90:
                    score = c * 0.02 + r
                    if score < best_score:
                        best_score = score
                        best_pt = (cx, cy)
        if best_pt != (sx, sy):
            self.get_logger().info(
                f'Ajuste seguro de meta: ({sx:.2f}, {sy:.2f}) [cost={base_cost}] -> '
                f'({best_pt[0]:.2f}, {best_pt[1]:.2f})'
            )
        return best_pt

    def send_nav2_goal(self, gx: float, gy: float):
        robot_xy = self.get_robot_xy()
        yaw = 0.0
        if robot_xy is not None:
            yaw = math.atan2(gy - robot_xy[1], gx - robot_xy[0])
        qx, qy, qz, qw = quaternion_from_yaw(yaw)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(gx)
        goal.pose.pose.position.y = float(gy)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.nav_goal_handle = None
        self.nav_result_future = None
        self.nav_send_future = self.nav_cli.send_goal_async(goal)

    def reset_internal_state(self):
        self.challenge_started = False
        self.challenge_finished = False
        self.active_plan_order = []
        self.current_task_id = None
        self.current_station = None
        self.last_arrived_station = None
        self.nav_retries = 0
        self.dynamic_replan_needed = False
        self.plan_accepted_phase = None
        self.replan_acked = False
        self.plan_step_stage = None
        self.get_task_future = None
        self.complete_done = False
        self.complete_failed = False
        self.ready_since = None
        self.last_start_sent_at = 0.0
        self.last_cmd_sent_at = 0.0
        self.standby_sent = False
        self.cancel_active_nav()

    # ------------------------------------------------------------------
    # Subscricoes ROS 2
    # ------------------------------------------------------------------
    def on_costmap(self, msg: OccupancyGrid):
        self.costmap = msg

    def on_mission(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f'Falha lendo /challenge04/mission: {exc}')
            return
        prev_phase = self.mission.get('phase') if self.mission else None
        self.mission = data
        if data.get('phase') == 'DYNAMIC' and prev_phase != 'DYNAMIC' and self.challenge_started:
            if not self.replan_acked and self.plan_accepted_phase != 'DYNAMIC':
                self.dynamic_replan_needed = True
                self.plan_accepted_phase = None

    def on_score(self, msg: String):
        try:
            self.last_score = json.loads(msg.data)
            if self.last_score.get('finished'):
                self.challenge_finished = True
        except Exception:
            pass

    def on_event(self, msg: String):
        try:
            ev = json.loads(msg.data)
        except Exception:
            return
        etype = ev.get('event')

        if etype == 'STARTED':
            self.challenge_started = True
            self.get_logger().info('Evento STARTED recebido do avaliador!')
        elif etype == 'RESET':
            self.get_logger().info('Evento RESET recebido; limpando estado interno.')
            self.reset_internal_state()
        elif etype in ('PLAN_ACCEPTED', 'PLAN_AUTO_ACCEPTED'):
            phase = ev.get('phase', 'INITIAL')
            self.plan_accepted_phase = phase
            order = ev.get('task_order')
            if isinstance(order, list) and order:
                self.active_plan_order = list(order)
            if not bool((self.mission or {}).get('require_plan_submission', True)):
                self.dynamic_replan_needed = False
            self.get_logger().info(
                f'Plano aceito ({phase}): {self.active_plan_order} | '
                f'eficiencia={ev.get("route_efficiency_ratio")}'
            )
        elif etype == 'PLAN_INVALID':
            self.get_logger().error(f'Plano rejeitado como invalido: {ev}')
        elif etype == 'ARRIVED':
            st = ev.get('station')
            self.last_arrived_station = st
            self.get_logger().info(
                f'ARRIVED confirmado pelo avaliador em {st} (d={ev.get("distance_m")} m)'
            )
        elif etype == 'TASK_COMPLETED':
            tid = ev.get('task_id')
            st = ev.get('station')
            if self.mission is not None:
                done = set(self.mission.get('completed_tasks', []))
                done.add(tid)
                self.mission['completed_tasks'] = sorted(done)
            self.complete_done = True
            self.get_logger().info(f'Tarefa {tid} ({ev.get("type")}) concluida em {st}!')
        elif etype == 'TASK_REJECTED':
            self.get_logger().warning(f'TASK_REJECTED: {ev}')
            reason = ev.get('reason', '')
            if reason == 'already_completed':
                self.complete_done = True
            else:
                self.complete_failed = True
        elif etype == 'NAVIGATION_REJECTED':
            self.get_logger().warning(f'NAVIGATION_REJECTED: {ev}')
        elif etype == 'DYNAMIC_CHANGE':
            blocked = ev.get('blocked_station', 'PACK_A')
            self.dynamic_replan_needed = True
            self.plan_accepted_phase = None
            self.replan_acked = False
            self.last_arrived_station = None
            self.current_task_id = None
            self.current_station = None
            self.get_logger().warn(
                f'[EVENTO DINAMICO] Estacao bloqueada: {blocked}! '
                f'BT vai interromper navegacao e replanejar...'
            )
            self.cancel_active_nav()
        elif etype in ('REPLAN_ACKNOWLEDGED', 'REPLAN_ACK_NOT_REQUIRED'):
            self.replan_acked = True
            self.dynamic_replan_needed = False
            self.get_logger().info(f'Replanejamento confirmado: {etype}')
        elif etype == 'FINISHED':
            self.challenge_finished = True
            score = ev.get('score', {})
            self.get_logger().info(
                f'=== PROVA FINALIZADA ({ev.get("reason")}) === '
                f'Pontuacao Final: {score.get("total")}/{score.get("maximum")} | '
                f'Componentes: {score.get("components")}'
            )
            self.cancel_active_nav()

    # ------------------------------------------------------------------
    # Reinicio sem fechar terminais (/warehouse_planner/restart_mission)
    # ------------------------------------------------------------------
    def on_restart_request(self, request, response):
        if self.restart_requested:
            response.success = False
            response.message = 'Reinicio ja em andamento.'
            return response
        self.get_logger().info('[RESTART] Pedido de reinicio do percurso recebido pela BT.')
        self.restart_requested = True
        self.restart_phase = None
        self.cancel_active_nav()
        response.success = True
        response.message = 'Reiniciando: robo volta para HOME e a prova recomeca automaticamente.'
        return response

    def publish_stop(self):
        self.stop_pub.publish(Twist())

    def publish_initial_pose(self):
        x, y, yaw = self.home_pose
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.02
        msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.02
        self.initialpose_pub.publish(msg)

    # ------------------------------------------------------------------
    # Despachante dos nos folha da Behavior Tree (/warehouse_bt/step)
    # ------------------------------------------------------------------
    def on_bt_step(self, request, response):
        name = request.name
        action = request.action
        handler = getattr(self, f'_bt_{name}', None)
        if handler is None:
            self.get_logger().error(f'Skill BT desconhecida: {name}')
            response.status = BT_FAILURE
            response.message = f'unknown_skill:{name}'
            return response
        status, msg = handler(action, time.monotonic())
        response.status = int(status)
        response.message = str(msg)
        return response

    def _bt_IsRestartRequested(self, action, now):
        return (BT_SUCCESS, 'restart') if self.restart_requested else (BT_FAILURE, 'no_restart')

    def _bt_PerformRestart(self, action, now):
        if action == 'halt':
            self.restart_phase = None
            return (BT_SUCCESS, 'halted')
        if action == 'start' or self.restart_phase is None:
            self.cancel_active_nav()
            self.restart_phase = 'STOP'
            self.restart_t0 = now
            self.restart_future = None
            self.restart_pose_pubs = 0
            self.publish_stop()
            return (BT_RUNNING, 'stopping')

        elapsed = now - self.restart_t0
        if self.restart_phase == 'STOP':
            self.publish_stop()
            if elapsed >= 1.0:
                if self.set_entity_cli.service_is_ready():
                    x, y, yaw = self.home_pose
                    qx, qy, qz, qw = quaternion_from_yaw(yaw)
                    req = SetEntityState.Request()
                    req.state.name = self.robot_name
                    req.state.reference_frame = 'world'
                    req.state.pose.position.x = x
                    req.state.pose.position.y = y
                    req.state.pose.position.z = 0.14
                    req.state.pose.orientation.x = qx
                    req.state.pose.orientation.y = qy
                    req.state.pose.orientation.z = qz
                    req.state.pose.orientation.w = qw
                    self.restart_future = self.set_entity_cli.call_async(req)
                else:
                    self.restart_future = None
                self.restart_phase = 'TELEPORT'
                self.restart_t0 = now
            return (BT_RUNNING, 'teleporting')

        if self.restart_phase == 'TELEPORT':
            self.publish_stop()
            done = self.restart_future is None or self.restart_future.done()
            if done or elapsed >= 3.0:
                self.get_logger().info('[RESTART] Robo em HOME; relocalizando AMCL...')
                self.restart_phase = 'LOCALIZE'
                self.restart_t0 = now
                self.restart_pose_pubs = 0
            return (BT_RUNNING, 'localizing')

        if self.restart_phase == 'LOCALIZE':
            self.publish_stop()
            if self.restart_pose_pubs < 3 and elapsed >= 0.5 * self.restart_pose_pubs:
                self.publish_initial_pose()
                self.restart_pose_pubs += 1
            if elapsed >= 2.0:
                self.clear_costmaps()
                if self.reset_cli.service_is_ready():
                    self.restart_future = self.reset_cli.call_async(Trigger.Request())
                else:
                    self.restart_future = None
                self.restart_phase = 'RESET_EVAL'
                self.restart_t0 = now
            return (BT_RUNNING, 'resetting_eval')

        if self.restart_phase == 'RESET_EVAL':
            done = self.restart_future is None or self.restart_future.done()
            if done or elapsed >= 3.0:
                self.reset_internal_state()
                self.clear_costmaps()
                self.restart_phase = None
                self.restart_requested = False
                self.get_logger().info('[RESTART] Avaliador reiniciado; BT retomando largada.')
                return (BT_SUCCESS, 'restarted')
            return (BT_RUNNING, 'waiting_reset')

        return (BT_FAILURE, 'invalid_restart_phase')

    def _bt_WaitMissionAndNav(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        robot_xy = self.get_robot_xy()
        nav_ready = self.nav_cli.server_is_ready()
        if self.mission is not None and robot_xy is not None and nav_ready:
            if self.ready_since is None:
                self.ready_since = now
            elif now - self.ready_since >= 1.5:
                return (BT_SUCCESS, 'ready')
        else:
            self.ready_since = None
            if now - getattr(self, '_last_wait_log_at', 0.0) >= 4.0:
                self._last_wait_log_at = now
                self.get_logger().info(
                    f'[BT] Aguardando sistema: mission={self.mission is not None}, '
                    f'tf_map_chassis={robot_xy is not None}, nav2={nav_ready}'
                )
        return (BT_RUNNING, 'waiting_system')

    def _bt_StartChallenge(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        if self.challenge_started:
            return (BT_SUCCESS, 'started')
        if self.auto_start and self.start_cli.service_is_ready():
            if now - self.last_start_sent_at >= 2.0:
                self.last_start_sent_at = now
                self.get_logger().info('Sistema pronto! Solicitando /challenge04/start via BT...')
                fut = self.start_cli.call_async(Trigger.Request())
                fut.add_done_callback(self._on_start_response)
        elif not self.auto_start and now - self.last_start_sent_at >= 5.0:
            self.last_start_sent_at = now
            self.get_logger().info('Sistema pronto! Aguardando /challenge04/start externo...')
        return (BT_RUNNING, 'waiting_start')

    def _bt_IsChallengeFinished(self, action, now):
        return (BT_SUCCESS, 'finished') if self.challenge_finished else (BT_FAILURE, 'running')

    def _bt_IsPlanUpToDate(self, action, now):
        if self.mission is None or self.dynamic_replan_needed:
            return (BT_FAILURE, 'needs_plan')
        req_plan = bool(self.mission.get('require_plan_submission', True))
        phase = self.mission.get('phase', 'INITIAL')
        if not req_plan:
            return (BT_SUCCESS, 'auto_ok') if self.active_plan_order else (BT_FAILURE, 'no_auto_plan')
        if phase == 'INITIAL':
            return (BT_SUCCESS, 'init_ok') if self.plan_accepted_phase == 'INITIAL' else (BT_FAILURE, 'need_init_plan')
        if phase == 'DYNAMIC':
            ok = (self.plan_accepted_phase == 'DYNAMIC' and self.replan_acked)
            return (BT_SUCCESS, 'dyn_ok') if ok else (BT_FAILURE, 'need_dyn_plan')
        return (BT_FAILURE, 'unknown_phase')

    def _submit_dp_plan(self):
        req_plan = bool(self.mission.get('require_plan_submission', True))
        if not req_plan:
            auto_order = self.mission.get('automatic_reference_order') or []
            if auto_order:
                self.active_plan_order = list(auto_order)
                self.dynamic_replan_needed = False
                return True
            return False
        robot_xy = self.get_robot_xy() or (
            float(self.mission['stations']['HOME']['x']),
            float(self.mission['stations']['HOME']['y']),
        )
        completed = set(self.mission.get('completed_tasks', []))
        order = solve_optimal_task_order(
            self.mission['tasks'], completed, self.mission['stations'], robot_xy
        )
        self.active_plan_order = order
        self.plan_accepted_phase = None
        self.send_command({'action': 'submit_plan', 'task_order': order})
        return True

    def _bt_FetchAndSubmitPlan(self, action, now):
        if action == 'halt':
            self.plan_step_stage = None
            self.get_task_future = None
            return (BT_SUCCESS, 'halted')
        if self.mission is None:
            return (BT_FAILURE, 'no_mission')

        if action == 'start':
            self.plan_step_stage = None
            self.get_task_future = None
            if self.mission.get('phase') == 'DYNAMIC' or self.dynamic_replan_needed:
                if self.get_task_cli.service_is_ready():
                    self.get_task_future = self.get_task_cli.call_async(Trigger.Request())
                    self.plan_step_stage = 'FETCH'
                    return (BT_RUNNING, 'fetching_dynamic')
            if not bool(self.mission.get('require_plan_submission', True)):
                if self._submit_dp_plan():
                    return (BT_SUCCESS, 'auto_plan_ready')
                return (BT_RUNNING, 'waiting_auto_plan')
            self._submit_dp_plan()
            self.plan_step_stage = 'WAIT_ACCEPT'
            return (BT_RUNNING, 'submitted')

        if self.plan_step_stage == 'FETCH':
            if self.get_task_future is not None and self.get_task_future.done():
                try:
                    resp = self.get_task_future.result()
                    if resp.success and resp.message:
                        self.mission = json.loads(resp.message)
                except Exception as exc:
                    self.get_logger().warning(f'Erro em get_task: {exc}')
                self.get_task_future = None
            if self.get_task_future is None and self.mission.get('phase') == 'DYNAMIC':
                if not bool(self.mission.get('require_plan_submission', True)):
                    if self._submit_dp_plan():
                        return (BT_SUCCESS, 'auto_dyn_ready')
                    return (BT_RUNNING, 'waiting_auto_dyn')
                self._submit_dp_plan()
                self.plan_step_stage = 'WAIT_ACCEPT'
            return (BT_RUNNING, 'fetching')

        phase = self.mission.get('phase', 'INITIAL')
        if self.plan_accepted_phase == phase:
            if phase == 'INITIAL':
                self.dynamic_replan_needed = False
            self.plan_step_stage = None
            return (BT_SUCCESS, 'plan_accepted')
        if now - self.last_cmd_sent_at >= 2.0:
            self._submit_dp_plan()
        return (BT_RUNNING, 'waiting_plan_accepted')

    def _bt_ConfirmReplanIfDynamic(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        if self.mission is None:
            return (BT_FAILURE, 'no_mission')
        phase = self.mission.get('phase', 'INITIAL')
        req_plan = bool(self.mission.get('require_plan_submission', True))
        if phase != 'DYNAMIC' or not req_plan or self.replan_acked:
            self.dynamic_replan_needed = False
            return (BT_SUCCESS, 'ack_ok')
        if action == 'start' or (now - self.last_cmd_sent_at >= 1.5):
            blocked = ','.join(self.mission.get('blocked_stations', [])) or 'PACK_A'
            self.send_command({
                'action': 'replan_ack',
                'reason': f'Rota reotimizada via BT apos interdicao de {blocked}',
            })
        return (BT_RUNNING, 'waiting_replan_ack')

    def _bt_SelectNextTask(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        if self.mission is None:
            return (BT_FAILURE, 'no_mission')

        tasks_by_id = {t['id']: t for t in self.mission.get('tasks', [])}
        completed = set(self.mission.get('completed_tasks', []))
        blocked_stations = set(self.mission.get('blocked_stations', []))

        if not self.mission.get('require_plan_submission', True):
            auto_order = self.mission.get('automatic_reference_order')
            if isinstance(auto_order, list) and auto_order:
                self.active_plan_order = list(auto_order)

        next_task = None
        for tid in self.active_plan_order:
            if tid in completed or tid not in tasks_by_id:
                continue
            candidate = tasks_by_id[tid]
            if set(candidate.get('depends_on', [])).issubset(completed):
                next_task = candidate
                break

        if next_task is None:
            # Missao inicial terminou antes dos 45s; sai da rota dos carrinhos enquanto aguarda
            if (not self.standby_sent
                    and self.mission.get('phase') == 'INITIAL'
                    and self.mission.get('dynamic_event_enabled', False)):
                robot_xy = self.get_robot_xy()
                if robot_xy is not None and abs(robot_xy[1] + 2.65) < 0.75:
                    self.standby_sent = True
                    safe_y = -3.75 if robot_xy[1] <= -2.45 else -1.55
                    self.get_logger().info(
                        f'[BT] Tarefas iniciais concluidas cedo; movendo para espera segura ({robot_xy[0]:.2f}, {safe_y:.2f})...'
                    )
                    self.send_nav2_goal(robot_xy[0], safe_y)
            return (BT_RUNNING, 'waiting_more_tasks')

        self.standby_sent = False

        station = next_task['station']
        if station in blocked_stations:
            return (BT_RUNNING, 'waiting_unblock')

        self.current_task_id = next_task['id']
        self.current_station = station
        self.nav_retries = 0
        self.get_logger().info(f'[BT] Tarefa selecionada: {self.current_task_id} -> {station}')
        return (BT_SUCCESS, self.current_task_id)

    def _bt_IsAlreadyAtStation(self, action, now):
        if not self.current_station or self.mission is None:
            return (BT_FAILURE, 'no_station')
        blocked = set(self.mission.get('blocked_stations', []))
        if self.current_station in blocked:
            return (BT_FAILURE, 'blocked')
        robot_xy = self.get_robot_xy()
        if robot_xy is None or self.last_arrived_station != self.current_station:
            return (BT_FAILURE, 'not_there')
        st = self.mission['stations'][self.current_station]
        dist = math.hypot(robot_xy[0] - float(st['x']), robot_xy[1] - float(st['y']))
        if dist <= (self.arrival_tolerance - 0.01):
            self.get_logger().info(
                f'[BT] Robo ja posicionado em {self.current_station} (d={dist:.2f} m).'
            )
            return (BT_SUCCESS, 'already_at_station')
        return (BT_FAILURE, 'too_far')

    def _bt_RequestStationNav(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        if not self.current_station or self.mission is None:
            return (BT_FAILURE, 'no_station')
        blocked = set(self.mission.get('blocked_stations', []))
        if self.current_station in blocked:
            return (BT_FAILURE, 'blocked')
        self.last_arrived_station = None
        self.send_command({'action': 'navigate', 'station': self.current_station})
        return (BT_SUCCESS, self.current_station)

    def _bt_NavigateToStation(self, action, now):
        if action == 'halt':
            self.cancel_active_nav()
            return (BT_SUCCESS, 'halted')
        if not self.current_station or self.mission is None:
            return (BT_FAILURE, 'no_station')
        blocked = set(self.mission.get('blocked_stations', []))
        if self.current_station in blocked:
            self.cancel_active_nav()
            return (BT_FAILURE, 'blocked')

        if action == 'start':
            st = self.mission['stations'][self.current_station]
            sx, sy = float(st['x']), float(st['y'])
            gx, gy = self.select_safe_goal(sx, sy, strict_center=(self.nav_retries > 0))
            if self.nav_retries >= 2:
                # Se Nav2 reportou SUCCEEDED mas AMCL tinha pequeno desvio, avanca um passo curto
                robot_xy = self.get_robot_xy()
                if robot_xy is not None:
                    dx, dy = sx - robot_xy[0], sy - robot_xy[1]
                    d = math.hypot(dx, dy)
                    if 0.05 < d < 1.2:
                        step = 0.25 * (self.nav_retries - 1)
                        gx = sx + (dx / d) * min(0.35, step)
                        gy = sy + (dy / d) * min(0.35, step)
            self.get_logger().info(
                f'[BT] Navegando para {self.current_station} ({self.current_task_id}): '
                f'meta=({gx:.2f}, {gy:.2f}) [tentativa {self.nav_retries + 1}]'
            )
            self.send_nav2_goal(gx, gy)
            return (BT_RUNNING, 'navigating')

        if self.last_arrived_station == self.current_station:
            self.cancel_active_nav()
            return (BT_SUCCESS, 'arrived')

        if self.nav_send_future is not None and self.nav_send_future.done():
            gh = self.nav_send_future.result()
            self.nav_send_future = None
            if gh is None or not gh.accepted:
                self.nav_retries += 1
                self.clear_costmaps()
                return (BT_FAILURE, 'goal_rejected')
            self.nav_goal_handle = gh
            self.nav_result_future = gh.get_result_async()

        if self.nav_result_future is not None and self.nav_result_future.done():
            res = self.nav_result_future.result()
            status = res.status if res else GoalStatus.STATUS_UNKNOWN
            self.nav_result_future = None
            self.nav_goal_handle = None
            if self.last_arrived_station == self.current_station:
                return (BT_SUCCESS, 'arrived')
            self.nav_retries += 1
            self.get_logger().warning(
                f'[BT] Nav2 encerrou (status={status}) antes de ARRIVED em {self.current_station}.'
            )
            if self.nav_retries % 2 == 0:
                self.clear_costmaps()
            return (BT_FAILURE, f'nav_ended:{status}')

        return (BT_RUNNING, 'navigating')

    def _bt_WaitEvaluatorArrived(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        if self.last_arrived_station == self.current_station:
            return (BT_SUCCESS, 'arrived')
        if action == 'start':
            self.wait_arrived_t0 = now
            return (BT_RUNNING, 'waiting_arrived')
        if now - self.wait_arrived_t0 >= 1.5:
            return (BT_FAILURE, 'arrived_timeout')
        return (BT_RUNNING, 'waiting_arrived')

    def _bt_CompleteCurrentTask(self, action, now):
        if action == 'halt':
            return (BT_SUCCESS, 'halted')
        if not self.current_task_id or self.mission is None:
            return (BT_FAILURE, 'no_task')

        req_plan = bool(self.mission.get('require_plan_submission', True))
        tid_to_send = self.current_task_id if req_plan else 'CURRENT'

        if action == 'start':
            self.complete_done = False
            self.complete_failed = False
            self.complete_t0 = now
            self.send_command({'action': 'complete', 'task_id': tid_to_send})
            return (BT_RUNNING, 'completing')

        if self.complete_done:
            self.current_task_id = None
            return (BT_SUCCESS, 'completed')
        if self.complete_failed:
            self.last_arrived_station = None
            return (BT_FAILURE, 'task_rejected')
        if now - self.complete_t0 >= 2.0:
            self.complete_t0 = now
            self.send_command({'action': 'complete', 'task_id': tid_to_send})
        return (BT_RUNNING, 'waiting_complete')

    def _on_start_response(self, future):
        try:
            resp = future.result()
            if resp.success:
                self.challenge_started = True
                self.get_logger().info(f'Start confirmado: {resp.message}')
            else:
                self.get_logger().warning(f'Start ainda nao aceito: {resp.message}')
        except Exception as exc:
            self.get_logger().warning(f'Erro chamando /challenge04/start: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = WarehousePlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

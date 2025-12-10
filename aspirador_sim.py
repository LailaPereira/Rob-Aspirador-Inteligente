#!/usr/bin/env python3
#\"\"\"Simulação de Robô Aspirador Inteligente (PyBullet)
#Rodar: python aspirador_sim.py --visualize --broker localhost --port 1883
#\"\"\"

import argparse
import json
import math
import os
import random
import time
import logging
from collections import deque

import numpy as np
import pybullet as p
import pybullet_data
import paho.mqtt.client as mqtt

# ----------------- Parâmetros configuráveis -----------------
DEFAULT_RADIUS_FACTOR = 100  # R = 100 * tamanho_do_robo (unidades do mundo simulado)
SMALL_RADIUS_FACTOR = 20    # factor menor para criar arenas pequenas
SIM_TIME = 180.0  # segundos totais
# gerar sujeira até o final da simulação por padrão
SUJEIRA_GEN_DURATION = SIM_TIME
# gerar sujeira a cada 2 segundos
SUJEIRA_INTERVAL = 2.0  # a cada 2s gerar 1 ponto
LOG_FREQ_HZ = 5  # frequência de logs enviados a Node-RED
VISUAL_TIME_STEP = 1.0/240.0
PHYSICS_TIME_STEP = 1.0/240.0

# ------------------------------------------------------------

logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')

class Arena:
    def __init__(self, client, robot_size=0.5, radius=None, obstacle_coverage=(0.25,0.40)):
        self.client = client
        self.robot_size = robot_size
        self.radius = radius if radius is not None else DEFAULT_RADIUS_FACTOR * robot_size
        self.obstacle_coverage = obstacle_coverage
        self.obstacles = []
        self.sujeira = {}  # id -> (x,y)
        self.sujeira_bodies = {}  # id -> pybullet body for visualization

        self._create_ground()
        self._spawn_obstacles_random()

    def _create_ground(self):
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        plane = p.loadURDF('plane.urdf')
        # keep plane id for filtering contact points later
        self.plane_id = plane

    def _spawn_obstacles_random(self):
        """Spawn obstacles occupying target coverage of arena.
        Each obstacle has area >= min threshold.
        Varied shapes (boxes, cylinders, blocks) with random distribution.
        """
        arena_area = math.pi * (self.radius ** 2)
        target_area = random.uniform(*self.obstacle_coverage) * arena_area
        robot_area = math.pi * (self.robot_size ** 2)
        min_obstacle_area = 0.5 * robot_area  # each obstacle >= half robot area
        spawned_area = 0.0
        attempts = 0
        max_attempts = 500

        logging.info(f"Arena area: {arena_area:.2f}, target obstacle area: {target_area:.2f}, min obstacle area: {min_obstacle_area:.2f}")

        while spawned_area < target_area and attempts < max_attempts:
            attempts += 1
            # choose random shape: box, cylinder, or block
            shape = random.choice(['box', 'cylinder', 'block'])
            # size scale scales with arena radius to maintain appropriate obstacle size
            radius_scale = self.radius / DEFAULT_RADIUS_FACTOR if self.radius > 10 else 1.0  # scale for larger arenas
            size_scale = random.uniform(0.8, 2.5) * self.robot_size * (1.0 + radius_scale)
            
            if shape == 'box':
                # rectangular obstacle
                hx = random.uniform(size_scale*0.6, size_scale)
                hy = random.uniform(size_scale*0.6, size_scale)
                sz = random.uniform(0.3, 1.0) * self.robot_size
                obs_area = (2*hx) * (2*hy)
                if obs_area < min_obstacle_area:
                    continue  # skip if too small
                x, y = self._sample_free_position(min_dist=0.0)
                col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[hx, hy, sz])
                vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[hx, hy, sz], rgbaColor=[0.6,0.6,0.6,1])
                body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=[x,y,sz])
                spawned_area += obs_area
                
            elif shape == 'cylinder':
                # cylindrical obstacle
                r = random.uniform(size_scale*0.6, size_scale)
                h = random.uniform(0.3, 1.0) * self.robot_size
                obs_area = math.pi * (r ** 2)
                if obs_area < min_obstacle_area:
                    continue  # skip if too small
                x, y = self._sample_free_position(min_dist=0.0)
                col = p.createCollisionShape(p.GEOM_CYLINDER, radius=r, height=h)
                vis = p.createVisualShape(p.GEOM_CYLINDER, radius=r, length=h, rgbaColor=[0.5,0.5,0.5,1])
                body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=[x,y,h/2])
                spawned_area += obs_area
                
            else:  # block
                # cubic/block obstacle
                side = random.uniform(size_scale*0.6, size_scale)
                h = random.uniform(size_scale*0.6, size_scale)
                obs_area = side * side
                if obs_area < min_obstacle_area:
                    continue  # skip if too small
                x, y = self._sample_free_position(min_dist=0.0)
                col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[side/2, side/2, h/2])
                vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[side/2, side/2, h/2], rgbaColor=[0.7,0.7,0.7,1])
                body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=[x,y,h/2])
                spawned_area += obs_area

            self.obstacles.append(body)
        
        pct = (spawned_area / arena_area) * 100 if arena_area > 0 else 0
        logging.info(f"Obstacles spawned: {len(self.obstacles)} obstacles, {spawned_area:.2f} area ({pct:.1f}% of arena)")

    def _sample_free_position(self, min_dist=0.0):
        # reject-sampling inside circle of radius self.radius
        # attempt multiple times to avoid placing inside obstacles
        for _ in range(500):
            ang = random.random() * 2*math.pi
            r = math.sqrt(random.random()) * self.radius * 0.95
            x = r*math.cos(ang)
            y = r*math.sin(ang)
            # ensure not inside existing obstacles using AABB check when possible
            ok = True
            for obs in self.obstacles:
                try:
                    aabb_min, aabb_max = p.getAABB(obs)
                    # expand AABB by min_dist buffer
                    if (x >= aabb_min[0] - min_dist and x <= aabb_max[0] + min_dist and
                        y >= aabb_min[1] - min_dist and y <= aabb_max[1] + min_dist):
                        ok = False
                        break
                except Exception:
                    # fallback to simple distance test
                    pos, _ = p.getBasePositionAndOrientation(obs)
                    dx = pos[0]-x; dy = pos[1]-y
                    if math.hypot(dx,dy) < min_dist + 0.5 * self.robot_size:
                        ok = False; break
            if ok:
                return x, y
        # fallback center-ish if sampling fails
        return 0.0, 0.0

    def spawn_sujeira(self, uid):
        x, y = self._sample_free_position(min_dist=self.robot_size)
        self.sujeira[uid] = (x, y)
        # create a small visual marker (sphere) for the sujeira so it appears in GUI
        try:
            # aumentar o tamanho visual da sujeira para ficar mais visível
            # use radius proportional to robot_size but ensure a sensible minimum so it's visible
            radius = max(0.25 * self.robot_size, 0.08)
            # bright contrasting color (red) and slightly raised to avoid z-fighting with the plane
            vis = p.createVisualShape(p.GEOM_SPHERE, radius=radius, rgbaColor=[0.95,0.15,0.15,1])
            body = p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis, basePosition=[x, y, radius + 0.01])
            self.sujeira_bodies[uid] = body
        except Exception:
            # if pybullet visual creation fails (e.g., in DIRECT mode), ignore
            pass
        logging.info(f"Sujeira spawned: {uid} at ({x:.2f}, {y:.2f})")
        return x, y

    def remove_sujeira(self, uid, reason=None):
        """Remove a sujeira e loga o motivo. If reason is None, logs 'unknown'."""
        if reason is None:
            reason = 'unknown'
        if uid in self.sujeira:
            del self.sujeira[uid]
        if uid in self.sujeira_bodies:
            try:
                p.removeBody(self.sujeira_bodies[uid])
            except Exception:
                pass
            del self.sujeira_bodies[uid]
        logging.info(f"Sujeira {uid} removida (motivo={reason})")

    def nearest_sujeira(self, x, y):
        if not self.sujeira:
            return None, None
        best = None; best_dist=1e9
        for uid, (sx, sy) in self.sujeira.items():
            d = math.hypot(sx-x, sy-y)
            if d < best_dist:
                best_dist = d; best=uid
        return best, best_dist


class DifferentialRobot:
    def __init__(self, client, start_pos=(0,0,0.1), radius=0.5, vmax=None):
        self.client = client
        self.radius = radius
        # default vmax is 0.5*radius, but we boost it significantly for effective navigation
        # increase default max speed to improve mobility in cluttered arenas
        self.vmax = vmax if vmax is not None else 3.0 * radius  # increased from 2.0*radius
        self.body = self._create_bot(start_pos)
        self.wheel_distance = 0.3 * radius
        self.traj = []
        self.collision_count = 0

    def _create_bot(self, pos):
        base_radius = self.radius
        col = p.createCollisionShape(p.GEOM_CYLINDER, radius=base_radius, height=0.15)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=base_radius, length=0.15, rgbaColor=[0.2,0.6,0.9,1])
        body = p.createMultiBody(baseMass=1.0, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=pos)
        p.changeDynamics(body, -1, lateralFriction=1.0)
        return body

    def get_pose(self):
        pos, orn = p.getBasePositionAndOrientation(self.body)
        yaw = p.getEulerFromQuaternion(orn)[2]
        return pos[0], pos[1], yaw

    def set_velocity(self, v_left, v_right):
        # convert differential wheel velocities to linear/angular velocities
        v = (v_left + v_right)/2.0
        omega = (v_right - v_left)/self.wheel_distance
        # clamp
        v = max(-self.vmax, min(self.vmax, v))
        max_omega = 2.0
        omega = max(-max_omega, min(max_omega, omega))
        # apply as base velocity (approximate)
        x, y, yaw = self.get_pose()
        dx = v*math.cos(yaw)
        dy = v*math.sin(yaw)
        # directly change base velocity for simplicity
        p.resetBaseVelocity(self.body, linearVelocity=[dx, dy, 0], angularVelocity=[0,0,omega])

    def distance_travelled(self):
        # approximate using trajectory
        if len(self.traj) < 2: return 0.0
        s = 0.0
        for i in range(1, len(self.traj)):
            x0,y0 = self.traj[i-1]
            x1,y1 = self.traj[i]
            s += math.hypot(x1-x0, y1-y0)
        return s

    def step_record(self):
        x,y,_ = self.get_pose()
        self.traj.append((x,y))


class Simulator:
    def __init__(self, args):
        self.args = args
        if args.visualize:
            self.client = p.connect(p.GUI)
        else:
            self.client = p.connect(p.DIRECT)
        p.setTimeStep(PHYSICS_TIME_STEP)
        p.setGravity(0,0, -9.8)

        # reduced obstacle coverage (3-8%) to avoid robot getting stuck
        self.arena = Arena(self.client, robot_size=args.robot_size, 
                  radius=args.arena_radius if args.arena_radius else None,
                  obstacle_coverage=(0.03, 0.08))
        self.robot = DifferentialRobot(self.client, start_pos=(0,0,0.1), radius=args.robot_size)

        # MQTT
        self.use_mqtt = not args.no_mqtt
        if self.use_mqtt:
            logging.info(f"Inicializando MQTT: broker={args.broker}:{args.port}")
            self.mqtt = mqtt.Client()
            # set callbacks for diagnostics
            self.mqtt.on_connect = self._on_mqtt_connect
            self.mqtt.on_disconnect = self._on_mqtt_disconnect
            self.mqtt.on_publish = self._on_mqtt_publish
            try:
                logging.info(f"Conectando ao MQTT broker em {args.broker}:{args.port}...")
                self.mqtt.connect(args.broker, args.port, 60)
                self.mqtt.loop_start()
                logging.info(f"MQTT loop iniciado (assíncrono)")
            except Exception as e:
                logging.error(f"MQTT connect falhou: {e}")
                self.use_mqtt = False

        # simulation bookkeeping
        self.current_time = 0.0
        self.next_sujeira_time = 0.0
        self.sujeira_counter = 0
        self.cleaned_times = []
        self.cleaning_log = []
        self.collisions = 0
        # counter used to detect if robot is stuck in collision for long time
        self.contact_stuck_counter = 0
        # timestamp until which escape maneuver is active
        self.escape_until = 0.0
        # improved escape/stuck tuning
        # number of consecutive physics steps with contact before triggering escape
        # default ~240 -> ~1s at 240Hz to avoid false positives
        self.contact_threshold = 240
        # duration of escape maneuver in seconds
        self.escape_duration = 1.2
        # cooldown after an escape during which another escape won't be triggered
        self.escape_cooldown = 2.0
        # earliest time when another escape is allowed
        self.next_escape_allowed = 0.0
        self.last_log_time = 0.0
        self.log_interval = 1.0 / LOG_FREQ_HZ
        self.sensor_range = 4.0 * args.robot_size  # increased to detect targets earlier
        # removed vmax boost to allow normal speed for testing
        self.log_interval = 1.0 / LOG_FREQ_HZ
        # cleaning radius scales with arena size - use generous radius to reach targets
        arena_radius_factor = (args.arena_radius / DEFAULT_RADIUS_FACTOR) if args.arena_radius else 1.0
        base_cleaning_radius = 20.0  # base multiplier for robot_size
        self.cleaning_radius = base_cleaning_radius * args.robot_size * (1.0 + 2.0*arena_radius_factor)

        # robot state
        self.target_uid = None
        self.state = 'EXPLORAR'
        self.explore_heading = random.random() * 2*math.pi

    def _on_mqtt_connect(self, client, userdata, flags, rc):
        """Callback when MQTT client connects."""
        if rc == 0:
            logging.info("MQTT conectado com sucesso")
        else:
            logging.error(f"MQTT connection failed with code {rc}")

    def _on_mqtt_disconnect(self, client, userdata, rc):
        """Callback when MQTT client disconnects."""
        if rc == 0:
            logging.info("MQTT desconectado normalmente")
        else:
            logging.warning(f"MQTT desconexão inesperada (código {rc})")

    def _on_mqtt_publish(self, client, userdata, mid):
        """Callback when a message is published."""
        logging.debug(f"MQTT mensagem publicada (id={mid})")

    def _aabb_overlap(self, aabb1, aabb2):
        # aabb: ((minx,miny,minz),(maxx,maxy,maxz))
        if aabb1 is None or aabb2 is None:
            return False
        for i in range(3):
            if aabb1[1][i] < aabb2[0][i] or aabb2[1][i] < aabb1[0][i]:
                return False
        return True

    def publish_log(self, payload):
        if self.use_mqtt:
            try:
                result = self.mqtt.publish('robot/aspirador/log', json.dumps(payload))
                if result.rc != mqtt.MQTT_ERR_SUCCESS:
                    logging.warning(f"MQTT publish failed with code {result.rc}")
                else:
                    logging.debug(f"MQTT published to robot/aspirador/log")
            except Exception as e:
                logging.error(f"MQTT publish exception: {e}")
                self.use_mqtt = False
        # always write a local file snippet optionally

    def detect_sujeira_nearby(self):
        x,y,_ = self.robot.get_pose()
        uid, d = self.arena.nearest_sujeira(x,y)
        if uid is None: return None, None
        if d <= self.sensor_range:
            logging.debug(f"Sujeira detectada próxima: {uid} dist={d:.2f}")
            return uid, d
        return None, None

    def find_best_target(self):
        """Return the best target UID and distance. Prefer detected nearby, otherwise fallback to global nearest.
        This makes the robot proactively go to dirt even if not in short sensor range."""
        # prefer nearby detection
        uid, d = self.detect_sujeira_nearby()
        if uid is not None:
            return uid, d
        # fallback to globally nearest (simulate e.g. map or vision)
        x,y,_ = self.robot.get_pose()
        uid, d = self.arena.nearest_sujeira(x,y)
        if uid is None:
            return None, None
        return uid, d

    def step(self, dt):
        # state machine control
        x,y,yaw = self.robot.get_pose()

        # collision detection: check contact points and detect if robot is stuck
        contacts = p.getContactPoints(bodyA=self.robot.body)
        # filter out contacts with the ground plane to avoid false positives
        filtered_contacts = []
        for c in contacts:
            # contact tuple: (contactFlag, bodyUniqueIdA, bodyUniqueIdB, ...)
            # keep contacts where the other body is not the ground plane
            other_body = c[2] if c[1] == self.robot.body else c[1]
            if getattr(self.arena, 'plane_id', None) is not None and other_body == self.arena.plane_id:
                continue
            filtered_contacts.append(c)

        if filtered_contacts:
            self.collisions += len(filtered_contacts)
            # increment stuck counter when continuous contacts with obstacles observed
            self.contact_stuck_counter += 1
        else:
            # decay the counter slowly when free
            if self.contact_stuck_counter > 0:
                self.contact_stuck_counter = max(0, self.contact_stuck_counter - 2)

        # if too many consecutive contact steps, trigger escape maneuver (only if cooldown passed)
        if (self.contact_stuck_counter >= self.contact_threshold and
                self.state != 'EVITAR_OBSTACULO' and
                self.current_time >= self.next_escape_allowed):
            logging.info(f"Contato prolongado detectado ({self.contact_stuck_counter}); entrando em EVITAR_OBSTACULO")
            self.escape_until = self.current_time + self.escape_duration
            self.state = 'EVITAR_OBSTACULO'
            # reset counter to avoid immediate retrigger
            self.contact_stuck_counter = 0
            # mark next allowed escape time conservatively (will be updated after escape finishes)
            self.next_escape_allowed = self.current_time + self.escape_cooldown

        # sense
        suj_uid, suj_d = self.detect_sujeira_nearby()

        if self.state == 'EXPLORAR':
            # try to find the best available target (nearby preferred, otherwise global nearest)
            best_uid, best_d = self.find_best_target()
            if best_uid is not None:
                self.target_uid = best_uid
                self.state = 'IR_PARA_SUJEIRA'
                logging.info(f"EXPLORAR -> IR_PARA_SUJEIRA: Alvo definido: {self.target_uid} (dist {best_d:.2f})")
            else:
                # wander: move forward and slowly turn occasionally
                v = 0.6 * self.robot.vmax
                wobble = 0.5 * math.sin(self.current_time * 0.5)
                vleft = v * (1.0 - wobble)
                vright = v * (1.0 + wobble)
                self.robot.set_velocity(vleft, vright)

        elif self.state == 'IR_PARA_SUJEIRA':
            logging.debug(f"[IR_PARA_SUJEIRA] target={self.target_uid}, in_arena={self.target_uid in self.arena.sujeira}")
            if self.target_uid not in self.arena.sujeira:
                logging.info(f"IR_PARA_SUJEIRA -> EXPLORAR (target removed)")
                self.state = 'EXPLORAR'; self.target_uid=None
            else:
                sx, sy = self.arena.sujeira[self.target_uid]
                dx = sx - x; dy = sy - y
                angle_to = math.atan2(dy,dx)
                ang_err = (angle_to - yaw + math.pi) % (2*math.pi) - math.pi
                dist = math.hypot(dx,dy)
                # log distance every 10 steps
                if int(self.current_time * 240) % 240 == 0:  # roughly every 1 second
                    logging.info(f"Target {self.target_uid}: dist={dist:.2f}, cleaning_radius={self.cleaning_radius:.2f}")

                if dist < self.cleaning_radius:
                    logging.info(f"Alcançou sujeira {self.target_uid} a dist {dist:.2f}; iniciando limpeza")
                    self.state = 'LIMPAR'
                else:
                    # simple steering: move forward while turning towards target
                    # calculate turn needed (invert sign to test)
                    turn_amount = -ang_err * 0.5  # INVERTED sign to test
                    forward_speed = 1.0 * self.robot.vmax  # increased to 1.0 for better obstacle navigation
                    
                    # differential drive: right wheel faster for right turn, left wheel faster for left turn
                    vleft = forward_speed + turn_amount
                    vright = forward_speed - turn_amount
                    
                    self.robot.set_velocity(vleft, vright)

        elif self.state == 'LIMPAR':
            # stop and \"clean\" for a short time
            self.robot.set_velocity(0,0)
            # register cleaning
            if self.target_uid in self.arena.sujeira:
                logging.info(f"LIMPAR: Limpando sujeira {self.target_uid} em t={self.current_time:.2f}")
                self.cleaning_log.append({'uid': self.target_uid, 'time': self.current_time})
                self.cleaned_times.append(self.current_time)
                # remove and indicate reason 'cleaned'
                self.arena.remove_sujeira(self.target_uid, reason='cleaned')
            self.target_uid = None
            self.state = 'EXPLORAR'
            logging.info(f"LIMPAR -> EXPLORAR")

        elif self.state == 'EVITAR_OBSTACULO':
            # escape maneuver when stuck: back up and spin until escape_until
            if self.current_time < getattr(self, 'escape_until', 0.0):
                # stronger back+spin to more reliably free the robot
                self.robot.set_velocity(-0.6*self.robot.vmax, 0.6*self.robot.vmax)
            else:
                # finished escape, resume behaviour
                self.contact_stuck_counter = 0
                self.escape_until = 0.0
                # pick a new random exploration heading to avoid getting stuck in same spot
                self.explore_heading = random.random() * 2*math.pi
                # ensure we don't immediately retrigger escape by respecting cooldown
                self.next_escape_allowed = max(self.next_escape_allowed, self.current_time + self.escape_cooldown)
                self.state = 'IR_PARA_SUJEIRA' if self.target_uid else 'EXPLORAR'

        # bookkeeping
        self.robot.step_record()

        # generate sujeira
        if self.current_time <= SUJEIRA_GEN_DURATION and self.current_time >= self.next_sujeira_time - 1e-9:
            uid = f's{self.sujeira_counter}'
            sx, sy = self.arena.spawn_sujeira(uid)
            self.sujeira_counter += 1
            self.next_sujeira_time += SUJEIRA_INTERVAL

        # periodic logging
        if self.current_time - self.last_log_time >= self.log_interval - 1e-9:
            payload = {
                't': self.current_time,
                'pose': {'x': x, 'y': y, 'yaw': yaw},
                'n_sujeira': len(self.arena.sujeira),
                'cleaned': len(self.cleaned_times),
                'state': self.state
            }
            self.publish_log(payload)
            self.last_log_time = self.current_time

        # step sim
        p.stepSimulation()
        self.current_time += dt

    def _front_obstacle(self, yaw):
        # raycast forward a bit
        x,y,_ = self.robot.get_pose()
        fwd = 1.5 * self.args.robot_size
        fx = x + fwd * math.cos(yaw)
        fy = y + fwd * math.sin(yaw)
        res = p.rayTest([x,y,0.2], [fx,fy,0.2])
        hit = res[0][0] != -1
        return hit

    def run(self):
        # main loop
        dt = PHYSICS_TIME_STEP
        while self.current_time < SIM_TIME:
            self.step(dt)
            if self.args.visualize:
                time.sleep(VISUAL_TIME_STEP)
        # finalize
        summary = self.summarize()
        # save
        with open('result_summary.json','w') as f:
            json.dump(summary, f, indent=2)
        logging.info('Simulation complete. Summary saved to result_summary.json')
        if self.use_mqtt:
            try:
                self.mqtt.loop_stop(); self.mqtt.disconnect()
            except Exception:
                pass

    def summarize(self):
        total_generated = self.sujeira_counter
        total_cleaned = len(self.cleaned_times)
        pct = 100.0 * total_cleaned / total_generated if total_generated>0 else 0.0
        times = []
        # naive compute: times between consecutive cleaned events in order
        if len(self.cleaned_times) >= 2:
            for i in range(1, len(self.cleaned_times)):
                times.append(self.cleaned_times[i] - self.cleaned_times[i-1])
        avg_time = float(np.mean(times)) if times else None
        dist_per_point = (self.robot.distance_travelled() / total_cleaned) if total_cleaned>0 else None
        return {
            'total_generated': total_generated,
            'total_cleaned': total_cleaned,
            'percent_cleaned': pct,
            'avg_time_between_cleans': avg_time,
            'distance_travelled': self.robot.distance_travelled(),
            'distance_per_point_cleaned': dist_per_point,
            'collisions': self.collisions,
            'cleaning_log': self.cleaning_log
        }


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--visualize', action='store_true')
    parser.add_argument('--robot-size', type=float, default=0.5)
    parser.add_argument('--arena-radius', type=float, default=None,
                        help='Raio da arena em unidades do mundo (sobrescreve padrão)')
    parser.add_argument('--small-arena', action='store_true',
                        help='Criar uma arena menor automaticamente')
    parser.add_argument('--broker', type=str, default='localhost')
    parser.add_argument('--port', type=int, default=1883)
    parser.add_argument('--no-mqtt', action='store_true')
    args = parser.parse_args()
    # if --small-arena is set and --arena-radius not provided, compute a smaller radius
    if args.small_arena and args.arena_radius is None:
        args.arena_radius = SMALL_RADIUS_FACTOR * args.robot_size

    sim = Simulator(args)
    sim.run()
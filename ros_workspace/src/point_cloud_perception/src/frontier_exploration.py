#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
import os
import math
import time
import csv
import numpy as np

class FrontierExploration(Node):

    def __init__(self):
        super().__init__('frontier_exploration')
        
        # PARAMETRI E STATO INTERNO
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.last_robot_x = None
        self.last_robot_y = None
        self.last_saved_x = None
        self.last_saved_y = None
        self.goal_in_progress = False
        self.map_data = None
        
        # VARIABILI DI ANCORAGGIO PER EVITARE LOOP
        self.current_target_x = 0.0
        self.current_target_y = 0.0
        self.blacklist = []  # Lista di tuple (x, y) delle mete già tentate
        
        # METRICHE DI PERFORMANCE
        self.start_time = time.time()
        self.total_distance = 0.0
        self.frontiers_reached = 0
        
        self.metrics_filename = "metrics_exploration.csv"
        self.trajectory_filename = "trajectory_robot.csv"

        self.get_logger().info("=== NODO FRONTIER EXPLORATION CON BLACKLIST AVVIATO ===")
        self.init_csv_files()

        self.callback_group = ReentrantCallbackGroup()

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        odom_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, odom_qos, callback_group=self.callback_group)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos, callback_group=self.callback_group)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.callback_group)

        # Controllo periodico ogni 2.0 secondi
        self.exploration_timer = self.create_timer(2.0, self.exploration_loop, callback_group=self.callback_group)
        self.get_logger().info("In attesa dei dati di mappa e odometria...")

    def init_csv_files(self):
        if not os.path.isfile(self.metrics_filename):
            with open(self.metrics_filename, mode='w', newline='') as f:
                csv.writer(f).writerow(["Tempo_Esplorazione_s", "Distanza_Percorsa_m", "Frontiere_Raggiunte"])
        if not os.path.isfile(self.trajectory_filename):
            with open(self.trajectory_filename, mode='w', newline='') as f:
                csv.writer(f).writerow(["x", "y", "timestamp"])

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        current_time = time.time() - self.start_time

        if self.last_robot_x is not None and self.last_robot_y is not None:
            dist = math.sqrt((self.robot_x - self.last_robot_x)**2 + (self.robot_y - self.last_robot_y)**2)
            if self.goal_in_progress:
                self.total_distance += dist

        if self.last_saved_x is None or math.sqrt((self.robot_x - self.last_saved_x)**2 + (self.robot_y - self.last_saved_y)**2) > 0.05:
            with open(self.trajectory_filename, mode='a', newline='') as f:
                csv.writer(f).writerow([self.robot_x, self.robot_y, round(current_time, 2)])
            self.last_saved_x = self.robot_x
            self.last_saved_y = self.robot_y

        self.last_robot_x = self.robot_x
        self.last_robot_y = self.robot_y

    def map_callback(self, msg):
        self.map_data = msg

    def exploration_loop(self):
        if self.map_data is None or self.goal_in_progress:
            return

        best_frontier = self.find_best_frontier_numpy()

        if best_frontier is not None:
            self.send_goal_to_nav2(best_frontier[0], best_frontier[1])
        else:
            if self.map_data.info.width > 10:
                self.get_logger().info("=== ESPLORAZIONE CONCLUSA: Nessuna frontiera raggiungibile rimasta! ===")
                self.export_final_metrics()
                rclpy.shutdown()

    def find_best_frontier_numpy(self):
        width = self.map_data.info.width
        height = self.map_data.info.height
        resolution = self.map_data.info.resolution
        origin_x = self.map_data.info.origin.position.x
        origin_y = self.map_data.info.origin.position.y
        
        grid = np.array(self.map_data.data).reshape((height, width))
        
        free_space = (grid == 0)
        unknown_space = (grid == -1)
        
        # Individuazione geometrica dei confini sconosciuti
        touches_unknown = np.zeros_like(free_space, dtype=bool)
        touches_unknown[:-1, :] |= unknown_space[1:, :]   # Sotto
        touches_unknown[1:, :]  |= unknown_space[:-1, :]  # Sopra
        touches_unknown[:, :-1] |= unknown_space[:, 1:]   # Destra
        touches_unknown[:, 1:]  |= unknown_space[:, :-1]  # Sinistra
        
        frontier_mask = free_space & touches_unknown
        
        # --- 1. FILTRO ANTI-RUMORE (Rimuove i pixel isolati) ---
        frontier_neighbors = np.zeros_like(frontier_mask, dtype=int)
        frontier_neighbors[:-1, :] += frontier_mask[1:, :]
        frontier_neighbors[1:, :]  += frontier_mask[:-1, :]
        frontier_neighbors[:, :-1] += frontier_mask[:, 1:]
        frontier_neighbors[:, 1:]  += frontier_mask[:, :-1]
        # Accetta la frontiera solo se ha almeno 1 pixel di frontiera adiacente (gruppi di >=2 pixel)
        frontier_mask = frontier_mask & (frontier_neighbors >= 1)
        
        y_indices, x_indices = np.where(frontier_mask)
        
        if len(x_indices) == 0:
            return None
            
        world_x = x_indices * resolution + origin_x
        world_y = y_indices * resolution + origin_y
        
        # Calcolo delle distanze dal robot
        distances = np.sqrt((world_x - self.robot_x)**2 + (world_y - self.robot_y)**2)
        
        # Escludiamo punti troppo vicini al robot (aumentato a 0.8m per superare la tolleranza Nav2)
        initial_valid_idx = np.where(distances > 0.8)[0]
        
        # --- 2. APPLICAZIONE DELLA BLACKLIST ---
        final_valid_idx = []
        for idx in initial_valid_idx:
            fx, fy = world_x[idx], world_y[idx]
            too_close_to_blacklist = False
            
            for bx, by in self.blacklist:
                # Se il punto è entro 0.75 metri da una meta vecchia o fallita, scartalo
                if math.sqrt((fx - bx)**2 + (fy - by)**2) < 0.75:
                    too_close_to_blacklist = True
                    break
            
            if not too_close_to_blacklist:
                final_valid_idx.append(idx)
                
        if not final_valid_idx:
            return None
            
        # Trova il punto più vicino tra quelli che hanno superato tutti i filtri
        best_idx = final_valid_idx[np.argmin(distances[final_valid_idx])]
        return (world_x[best_idx], world_y[best_idx])

    def send_goal_to_nav2(self, x, y):
        self.goal_in_progress = True
        self.current_target_x = x
        self.current_target_y = y
        self.get_logger().info(f"🚀 Meta selezionata: X={x:.2f}, Y={y:.2f}. Invio a Nav2...")
        
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Server di Nav2 non disponibile!")
            self.goal_in_progress = False
            return
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = 1.0

        self._send_goal_future = self.nav_client.send_goal_async(goal_msg)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("❌ Meta RIFIUTATA da Nav2 (punto occupato o fuori mappa). Aggiungo alla Blacklist.")
            # Se viene rifiutata subito, la blacklistiamo per non richiederla al prossimo ciclo
            self.blacklist.append((self.current_target_x, self.current_target_y))
            self.goal_in_progress = False
            return

        self.get_logger().info("✔ Meta ACCETTATA. Navigazione in corso...")
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.goal_done_callback)

    def goal_done_callback(self, future):
        status = future.result().status
        if status == 4: # STATUS_SUCCEEDED
            self.frontiers_reached += 1
            self.get_logger().info("🎉 Frontiera raggiunta con successo!")
        else:
            self.get_logger().warn(f"⚠ Spostamento fallito o interrotto (Stato: {status}).")
        
        # In ogni caso (successo o fallimento), inseriamo la coordinata nella blacklist.
        # Se era una frontiera reale ed è stata raggiunta, i nuovi dati laser l'avranno cancellata dalla mappa.
        # Se era una frontiera fantasma (es. dietro un muro), la blacklist impedirà al robot di riprovarci.
        self.blacklist.append((self.current_target_x, self.current_target_y))
        self.goal_in_progress = False

    def export_final_metrics(self):
        duration = time.time() - self.start_time
        with open(self.metrics_filename, mode='a', newline='') as f:
            csv.writer(f).writerow([round(duration, 2), round(self.total_distance, 2), self.frontiers_reached])
        self.get_logger().info(f"💾 Metriche salvate in: {os.path.abspath(self.metrics_filename)}")

def main(args=None):
    rclpy.init(args=args)
    node = FrontierExploration()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Arresto manuale...")
    finally:
        if rclpy.ok():
            node.export_final_metrics()
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
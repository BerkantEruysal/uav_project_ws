#!/usr/bin/env python3
import asyncio
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PointStamped
from mavsdk.telemetry import FlightMode
from mavsdk import System
from mavsdk.offboard import Attitude

from estimator_utils.kalman_filter import LinearKalmanFilter

class InterceptorControlNode(Node):
    """
    Interceptor Control Node responsible for receiving target radar data
    and controlling the interceptor UAV via MAVSDK.
    """
    def __init__(self):
        super().__init__('interceptor_control_node')
        
        # QoS profile for reliable radar subscription (matches radar_simulator)
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.radar_sub = self.create_subscription(
            PointStamped,
            '/radar/target_pos',
            self.radar_callback,
            qos_reliable
        )
        
        self.get_logger().info("Interceptor Control Node started. Listening to /radar/target_pos")
        self.drone = System()
        
        # Initialize Kalman Filter for radar target processing
        self.kf = LinearKalmanFilter(measurement_noise_std=15.0)
        self.filtered_target_pos = None
        
    def radar_callback(self, msg: PointStamped):
        """Callback for receiving radar target position."""
        x = msg.point.x
        y = msg.point.y
        z = msg.point.z
        
        # Apply the Kalman Filter to the incoming noisy radar data
        current_time = self.get_clock().now().nanoseconds / 1e9
        filtered_x, filtered_y, filtered_z = self.kf.update(x, y, z, current_time)
        
        # Store for use in future control loops
        self.filtered_target_pos = (filtered_x, filtered_y, filtered_z)
       
    async def run(self):
        """Main asyncio loop for MAVSDK operations."""
        self.get_logger().info("Connecting to drone on udpin://0.0.0.0:14541...")
        try:
            await self.drone.connect(system_address="udpin://0.0.0.0:14541")
            
            self.get_logger().info("Waiting for drone to connect...")
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    self.get_logger().info("Connected to drone!")
                    break
            
            # 1. Check if drone is currently flying
            self.get_logger().info("Checking if drone is already flying...")
            
            self.get_logger().info("Waiting for drone to have a global position estimate...")
            async for health in self.drone.telemetry.health():
                if health.is_global_position_ok and health.is_home_position_ok:
                    self.get_logger().info("Global position estimate ok")
                    break

            is_in_air = False
            async for in_air in self.drone.telemetry.in_air():
                is_in_air = in_air
                break
                
          
            current_flight_mode = None
            async for fm in self.drone.telemetry.flight_mode():
                current_flight_mode = fm
                break

            if is_in_air:
                if current_flight_mode == FlightMode.TAKEOFF:
                    self.get_logger().info("Drone is currently in TAKEOFF mode. Waiting for it to finish...")
                    async for fm in self.drone.telemetry.flight_mode():
                        if fm != FlightMode.TAKEOFF:
                            self.get_logger().info(f"Takeoff finished, current mode is {fm}. Proceeding to Offboard...")
                            break
                else:
                    self.get_logger().info(f"Drone is already flying (Mode: {current_flight_mode}). Proceeding to Offboard...")
            else:
                self.get_logger().info("Drone is on the ground. Initiating Takeoff sequence...")
                self.get_logger().info("Arming drone...")
                await self.drone.action.arm()
                self.get_logger().info("Taking off...")
                await self.drone.action.takeoff()
                
                self.get_logger().info("Waiting for takeoff to complete...")
                takeoff_started = False
                async for fm in self.drone.telemetry.flight_mode():
                    if fm == FlightMode.TAKEOFF:
                        takeoff_started = True
                    elif takeoff_started and fm != FlightMode.TAKEOFF:
                        self.get_logger().info(f"Takeoff completed, transitioned to mode: {fm}")
                        break
                    elif not takeoff_started and fm in [FlightMode.HOLD, FlightMode.LOITER, FlightMode.MISSION]:
                        self.get_logger().info(f"Mode transitioned to {fm}. Assuming takeoff done.")
                        break

            # 2. Setup Offboard mode with set_attitude as proof of concept
          

            self.get_logger().info("Setting initial attitude setpoint before starting offboard (required by PX4)...")
            initial_attitude = Attitude(0.0, 0.0, 0.0, 0.6)
            await self.drone.offboard.set_attitude(initial_attitude)
            
            self.get_logger().info("Starting Offboard mode...")
            try:
                await self.drone.offboard.start()
            except Exception as e:
                self.get_logger().error(f"Starting offboard mode failed: {e}")
                return

            self.get_logger().info("Offboard started. Rolling right for 2 seconds...")
            await self.drone.offboard.set_attitude(Attitude(30.0, 0.0, 0.0, 0.6))
            await asyncio.sleep(2.0)

            self.get_logger().info("Rolling left for 2 seconds...")
            await self.drone.offboard.set_attitude(Attitude(-30.0, 0.0, 0.0, 0.6))
            await asyncio.sleep(2.0)

            self.get_logger().info("Leveling out...")
            await self.drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, 0.6))
            
            # Keep the MAVSDK loop running. Future control logic goes here.
            while True:
                await self.drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, 0.6))
                await asyncio.sleep(4.5)
                await self.drone.offboard.set_attitude(Attitude(-30.0, 0.0, 0.0, 0.6))
             
                await asyncio.sleep(4.5)
                await self.drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, 0.6))
                await asyncio.sleep(4.5)
                
        except asyncio.CancelledError:
            self.get_logger().info("MAVSDK asyncio task cancelled.")
        except Exception as e:
            self.get_logger().error(f"Error in drone connection: {e}")

def ros_spin_thread(node):
    """Runs the ROS 2 spin loop in a separate thread."""
    try:
        rclpy.spin(node)
    except Exception as e:
        node.get_logger().error(f"Error in ROS spin thread: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = InterceptorControlNode()
    
    # Run ROS 2 spin in a separate thread so it doesn't block asyncio
    spin_thread = threading.Thread(target=ros_spin_thread, args=(node,), daemon=True)
    spin_thread.start()
    
    # Run asyncio loop in the main thread for MAVSDK
    try:
        asyncio.run(node.run())
    except KeyboardInterrupt:
        node.get_logger().info("Interceptor node shutting down via KeyboardInterrupt...")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)

if __name__ == '__main__':
    main()

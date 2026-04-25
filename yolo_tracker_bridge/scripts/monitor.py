#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
YOLO Tracker Bridge Monitor Node

This node provides comprehensive monitoring of the yolo_tracker_bridge node
by subscribing to its key output topics and displaying real-time status
information in a structured terminal dashboard.

Author: Auto-generated monitoring node
Date: 2025-11-05
"""

import rospy
import os
import sys
from datetime import datetime
from collections import deque
from threading import Lock

# ROS message imports
from yolo_tracker_msgs.msg import TrackedAgentArray, TrackedIDMappingArray
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String


class TrackerMonitorNode:
    """
    ROS node for monitoring yolo_tracker_bridge performance and status.
    
    This node subscribes to tracking data, diagnostics, and error logs,
    then displays a comprehensive dashboard in the terminal.
    """
    
    def __init__(self):
        """Initialize the monitor node and set up subscribers."""
        rospy.init_node('yolo_tracker_monitor', anonymous=False)
        rospy.loginfo("Initializing YOLO Tracker Bridge Monitor...")
        
        # Load parameters
        self.detections_topic = rospy.get_param('~detections_topic', '/tracker/detections')
        self.diagnostics_topic = rospy.get_param('~diagnostics_topic', '/diagnostics')
        self.error_log_topic = rospy.get_param('~error_log_topic', '/tracker/error_log')
        self.id_mapping_topic = rospy.get_param('~id_mapping_topic', '/tracker/id_mappings')
        self.update_rate = rospy.get_param('~update_rate', 5.0)
        self.max_error_logs = rospy.get_param('~max_error_logs', 5)
        
        # Thread-safe data storage
        self.data_lock = Lock()
        
        # Tracking data
        self.tracked_agents = []
        self.tracking_frame_id = ""
        self.tracking_timestamp = None
        
        # ID mapping data
        self.id_mappings = []
        
        # Diagnostics data
        self.node_status = "UNKNOWN"
        self.status_message = "Waiting for data..."
        self.avg_proc_time = 0.0
        self.max_proc_time = 0.0
        self.min_proc_time = 0.0
        self.current_fps = 0.0
        self.tf_failures = 0
        self.callback_failures = 0
        self.callbacks_received = 0
        self.callbacks_processed = 0
        self.callbacks_failed = 0
        self.detections_received = 0
        self.detections_processed = 0
        self.detections_filtered = 0
        self.tracker_updates = 0
        self.tracker_failures = 0
        self.total_tracks_published = 0
        self.last_error_type = "None"
        self.proc_time_threshold = 100.0
        self.fps_threshold = 5.0
        
        # Error log buffer (FIFO queue)
        self.error_logs = deque(maxlen=self.max_error_logs)
        
        # Last update time
        self.last_update_time = datetime.now()
        
        # Create subscribers
        rospy.loginfo(f"Subscribing to {self.detections_topic}...")
        self.detections_sub = rospy.Subscriber(
            self.detections_topic,
            TrackedAgentArray,
            self.tracked_agents_callback,
            queue_size=10
        )
        
        rospy.loginfo(f"Subscribing to {self.diagnostics_topic}...")
        self.diagnostics_sub = rospy.Subscriber(
            self.diagnostics_topic,
            DiagnosticArray,
            self.diagnostics_callback,
            queue_size=10
        )
        
        rospy.loginfo(f"Subscribing to {self.error_log_topic}...")
        self.error_log_sub = rospy.Subscriber(
            self.error_log_topic,
            String,
            self.error_log_callback,
            queue_size=100
        )
        
        rospy.loginfo(f"Subscribing to {self.id_mapping_topic}...")
        self.id_mapping_sub = rospy.Subscriber(
            self.id_mapping_topic,
            TrackedIDMappingArray,
            self.id_mapping_callback,
            queue_size=10
        )
        
        # Create display timer
        self.display_timer = rospy.Timer(
            rospy.Duration(1.0 / self.update_rate),
            self.display_callback
        )
        
        rospy.loginfo("Monitor node initialized successfully!")
        rospy.loginfo("="*80)
    
    def tracked_agents_callback(self, msg):
        """
        Callback for receiving tracked agents data.
        
        Args:
            msg (TrackedAgentArray): Array of currently tracked agents
        """
        with self.data_lock:
            self.tracked_agents = msg.agents
            self.tracking_frame_id = msg.header.frame_id
            self.tracking_timestamp = msg.header.stamp
    
    def id_mapping_callback(self, msg):
        """Callback for receiving ID mapping data."""
        with self.data_lock:
            # Sort mappings: active first, then by tracked_id
            self.id_mappings = sorted(
                msg.mappings, 
                key=lambda m: (not m.is_active, m.tracked_id)
            )
    
    def diagnostics_callback(self, msg):
        """
        Callback for receiving diagnostics data.
        
        Args:
            msg (DiagnosticArray): Diagnostic information from the tracker
        """
        with self.data_lock:
            # Find the yolo_tracker_bridge diagnostic status
            for status in msg.status:
                if 'tracker' in status.name.lower() or 'yolo' in status.name.lower():
                    # Update status level
                    level_map = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}
                    self.node_status = level_map.get(status.level, "UNKNOWN")
                    self.status_message = status.message
                    
                    # Parse key-value pairs
                    for kv in status.values:
                        key = kv.key.lower()
                        value = kv.value
                        
                        try:
                            # Performance metrics
                            if key == 'avg_processing_time_ms':
                                self.avg_proc_time = float(value)
                            elif key == 'max_processing_time_ms':
                                self.max_proc_time = float(value)
                            elif key == 'min_processing_time_ms':
                                self.min_proc_time = float(value)
                            elif key == 'current_fps':
                                self.current_fps = float(value)
                            elif key == 'processing_time_threshold_ms':
                                self.proc_time_threshold = float(value)
                            elif key == 'fps_threshold':
                                self.fps_threshold = float(value)
                            
                            # Error counts
                            elif key == 'tf_transform_failures':
                                self.tf_failures = int(value)
                            elif key == 'callback_failures':
                                self.callback_failures = int(value)
                            
                            # Callback statistics
                            elif key == 'callbacks_received':
                                self.callbacks_received = int(value)
                            elif key == 'callbacks_processed':
                                self.callbacks_processed = int(value)
                            elif key == 'callbacks_failed':
                                self.callbacks_failed = int(value)
                            
                            # Detection statistics
                            elif key == 'detections_received':
                                self.detections_received = int(value)
                            elif key == 'detections_processed':
                                self.detections_processed = int(value)
                            elif key == 'detections_filtered':
                                self.detections_filtered = int(value)
                            
                            # Tracker statistics
                            elif key == 'tracker_updates':
                                self.tracker_updates = int(value)
                            elif key == 'tracker_update_failures':
                                self.tracker_failures = int(value)
                            elif key == 'total_tracks_published':
                                self.total_tracks_published = int(value)
                            
                            # Last error type
                            elif key == 'last_error_type':
                                self.last_error_type = value
                                
                        except (ValueError, TypeError) as e:
                            rospy.logwarn_throttle(5.0, f"Failed to parse diagnostic value '{key}': {e}")
                    
                    break  # Found our tracker diagnostic, no need to continue
    
    def error_log_callback(self, msg):
        """
        Callback for receiving error log messages.
        
        Args:
            msg (String): Error log message
        """
        with self.data_lock:
            self.error_logs.append(msg.data)
    
    def display_callback(self, event):
        """
        Timer callback to refresh the terminal dashboard display.
        
        Args:
            event (TimerEvent): ROS timer event (unused)
        """
        # Clear terminal screen
        os.system('clear' if os.name != 'nt' else 'cls')
        
        # Update last update time
        self.last_update_time = datetime.now()
        
        # Thread-safe data copy
        with self.data_lock:
            agents = list(self.tracked_agents)
            error_logs = list(self.error_logs)
            id_mappings = list(self.id_mappings)
            
            # Copy all diagnostic data
            status = self.node_status
            status_msg = self.status_message
            avg_time = self.avg_proc_time
            max_time = self.max_proc_time
            min_time = self.min_proc_time
            fps = self.current_fps
            tf_fails = self.tf_failures
            cb_fails = self.callback_failures
            cb_rcvd = self.callbacks_received
            cb_proc = self.callbacks_processed
            cb_fail = self.callbacks_failed
            det_rcvd = self.detections_received
            det_proc = self.detections_processed
            det_filt = self.detections_filtered
            trk_upd = self.tracker_updates
            trk_fail = self.tracker_failures
            tot_pub = self.total_tracks_published
            last_err = self.last_error_type
            proc_thresh = self.proc_time_threshold
            fps_thresh = self.fps_threshold
        
        # Build dashboard display
        self._print_header()
        self._print_overall_status(status, status_msg, avg_time, proc_thresh, 
                                   fps, fps_thresh, tf_fails, cb_fails)
        self._print_error_logs(error_logs)
        self._print_tracked_agents(agents)
        self._print_id_mappings(id_mappings)
        self._print_detailed_statistics(cb_rcvd, cb_proc, cb_fail, 
                                       det_rcvd, det_proc, det_filt,
                                       trk_upd, trk_fail, tot_pub, 
                                       last_err, min_time, max_time)
    
    def _print_header(self):
        """Print the dashboard header."""
        timestamp = self.last_update_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        print("=" * 90)
        print(f"{'YOLO Tracker Bridge Monitor':^90}")
        print(f"Last Updated: {timestamp:^90}")
        print("=" * 90)
    
    def _print_overall_status(self, status, status_msg, avg_time, proc_thresh,
                             fps, fps_thresh, tf_fails, cb_fails):
        """Print the overall status section."""
        print("\n--- [ 1. Overall Status ] " + "-" * 64)
        
        # Color code status
        status_display = status
        if status == "OK":
            status_display = f"\033[92m{status}\033[0m"  # Green
        elif status == "WARN":
            status_display = f"\033[93m{status}\033[0m"  # Yellow
        elif status == "ERROR":
            status_display = f"\033[91m{status}\033[0m"  # Red
        
        print(f"Node Status      : {status_display}")
        print(f"Status Message   : {status_msg}")
        print(f"Avg Proc Time    : {avg_time:7.2f} ms  (Threshold: {proc_thresh:.1f} ms)")
        print(f"Current FPS      : {fps:7.2f} Hz   (Threshold: {fps_thresh:.1f} Hz)")
        print(f"TF Failures      : {tf_fails}")
        print(f"Callback Fails   : {cb_fails}")
    
    def _print_error_logs(self, error_logs):
        """Print the recent error logs section."""
        print("\n--- [ 2. Recent Error Logs (Latest {}) ] ".format(len(error_logs)) + "-" * 46)
        
        if not error_logs:
            print("No errors logged yet.")
        else:
            for log in reversed(error_logs):  # Show newest first
                # Truncate very long messages
                if len(log) > 85:
                    log = log[:82] + "..."
                print(f"  {log}")
    
    def _print_tracked_agents(self, agents):
        """Print the tracked agents table."""
        print("\n--- [ 3. Currently Tracked Agents (Total: {}) ] ".format(len(agents)) + "-" * 41)
        
        if not agents:
            print("No agents currently tracked.")
        else:
            # Table header
            print("-" * 90)
            print(f"| {'ID':<6} | {'Position (x, y, z)':<28} | {'Velocity (x, y, z)':<28} | {'Static':<6} | {'Len':<5} |")
            print("-" * 90)
            
            # Table rows (limit to first 10 agents to avoid screen overflow)
            display_agents = agents[:10]
            for agent in display_agents:
                pos = agent.position
                vel = agent.velocity
                static_str = "True" if agent.is_static else "False"
                
                print(f"| {agent.id:<6} | "
                      f"({pos.x:6.2f}, {pos.y:6.2f}, {pos.z:6.2f}) | "
                      f"({vel.x:6.2f}, {vel.y:6.2f}, {vel.z:6.2f}) | "
                      f"{static_str:<6} | "
                      f"{agent.track_length:<5} |")
            
            print("-" * 90)
            
            if len(agents) > 10:
                print(f"... and {len(agents) - 10} more agents (showing first 10)")
    
    def _print_id_mappings(self, mappings):
        """Print the original to tracked ID mappings."""
        print("\n--- [ 4. ID Mappings (Original -> Tracked) (Total: {}) ] ".format(len(mappings)) + "-" * 23)
        
        if not mappings:
            print("No ID mappings received yet.")
        else:
            print("-" * 90)
            print(f"| {'Original ID':<40} | {'Tracked ID':<15} | {'Status':<15} |")
            print("-" * 90)
            
            display_mappings = mappings[:15]
            for m in display_mappings:
                status_str = f"\033[92mActive\033[0m" if m.is_active else f"\033[90mExpired\033[0m"
                original_id_str = (m.original_id[:37] + '...') if len(m.original_id) > 40 else m.original_id
                print(f"| {original_id_str:<40} | {m.tracked_id:<15} | {status_str:<24} |")

            print("-" * 90)

            if len(mappings) > 15:
                print(f"... and {len(mappings) - 15} more mappings (showing first 15)")
    
    def _print_detailed_statistics(self, cb_rcvd, cb_proc, cb_fail,
                                   det_rcvd, det_proc, det_filt,
                                   trk_upd, trk_fail, tot_pub,
                                   last_err, min_time, max_time):
        """Print the detailed statistics section."""
        print("\n--- [ 5. Detailed Statistics ] " + "-" * 55)
        
        print(f"Callbacks (Received/Processed/Failed)  : {cb_rcvd} / {cb_proc} / {cb_fail}")
        print(f"Detections (Rcvd/Proc/Filtered)        : {det_rcvd} / {det_proc} / {det_filt}")
        print(f"Tracker (Updates/Failures)             : {trk_upd} / {trk_fail}")
        print(f"Total Tracks Published                 : {tot_pub}")
        print(f"Processing Time (Min/Max)              : {min_time:.2f} ms / {max_time:.2f} ms")
        print(f"Last Error Type                        : {last_err}")
        
        print("\n" + "=" * 90)
        print("Press Ctrl+C to exit monitor")
        print("=" * 90)
    
    def run(self):
        """Run the monitor node (blocking call)."""
        try:
            rospy.spin()
        except KeyboardInterrupt:
            rospy.loginfo("Monitor node shutting down...")
        finally:
            # Clean up
            self.display_timer.shutdown()


def main():
    """Main entry point for the monitor node."""
    try:
        monitor = TrackerMonitorNode()
        monitor.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Fatal error in monitor node: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


if __name__ == '__main__':
    main()


#!/usr/bin/env python3
import os
import threading
import subprocess
import time
import datetime

import rclpy
from rclpy.node import Node

from std_msgs.msg import Empty
from data_collection_msgs.msg import DataRecordingRequest
from data_collection_msgs.srv import GetTopics

class DataCollectionInterface(Node):
    """Node that handles robot data recording.
    """
    # Indicates whether the node is running
    running = False

    # Indicates whether a data recording process is ongoing
    recording_data = False

    # Message from a data recording request
    data_recording_request = None

    # Indicates whether an ongoing data recording process should be cancelled
    cancel_data_recording = False

    # Background process on which data recording is performed
    data_recording_process = None

    # ROS server for obtaining available ROS topics
    get_topics_service = None

    # Subscriber for data recording requests
    record_data_sub = None

    # Subscriber for data recording cancellation requests
    cancel_data_recording_sub = None

    def __init__(self, name='data_collection_interface'):
        super().__init__(name,
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)

        self.running = True
        self.recording_data = False
        self.data_recording_request = None
        self.cancel_data_recording = False
        self.data_recording_process = None

        self.data_dir = self.get_parameter_or('data_dir',
                                              rclpy.Parameter('data_dir', rclpy.Parameter.Type.STRING, os.environ['HOME'])).value
        if not os.path.isdir(self.data_dir):
            self.get_logger().info(f'Creating data directory {self.data_dir}')
            os.mkdir(self.data_dir)

        self.get_topics_service = self.create_service(GetTopics, 'get_topics', self.get_topics_cb)
        self.record_data_sub = self.create_subscription(DataRecordingRequest, 'record_data', self.record_data_request_cb, 1)
        self.cancel_data_recording_sub = self.create_subscription(Empty, 'record_data_cancel', self.record_data_cancel_cb, 1)

    def handle_data_recording(self):
        """Waits for data recording requests, starts a recording process if a request
        is received, and stops the recording if a cancellation request is received.
        Should run on a background thread, as it is a blocking call.
        """
        while self.running:
            while not self.recording_data:
                time.sleep(0.5)

            timestamp_now = self.get_clock().now().nanoseconds * 1e-9
            datetime_now = datetime.datetime.fromtimestamp(timestamp_now)

            rosbag_name = '{0}-{1}-{2}-{3}-{4}-{5}'.format(str(datetime_now.year), str(datetime_now.month), str(datetime_now.day),
                                                           str(datetime_now.hour), str(datetime_now.minute), str(datetime_now.second))
            rosbag_path = os.path.join(self.data_dir, rosbag_name)

            self.get_logger().info(f'Starting data recording. Data path: {rosbag_path}')
            self.data_recording_process = subprocess.Popen(['ros2', 'bag', 'record', '-o', rosbag_path] + self.data_recording_request.topics)
            self.recording_data = True
            while self.recording_data:
                time.sleep(0.5)
                if self.cancel_data_recording:
                    self.data_recording_process.terminate()
                    self.data_recording_process = None
                    self.recording_data = False
                    self.cancel_data_recording = False
            self.get_logger().info(f'Done recording data at {rosbag_path}')

    def get_topics_cb(self, request: GetTopics.Request, response: GetTopics.Response):
        """Service callback returning a list of available topic names.

        Keyword arguments:
        request: data_collection_msgs.srv.GetTopics.Request -- Empty request
        response: data_collection_msgs.srv.GetTopics.Response -- Response containing a list 'topics' of topic names

        """
        response.topics = [topic for (topic, _) in self.get_topic_names_and_types()]
        return response

    def record_data_request_cb(self, data_recording_request: DataRecordingRequest):
        """Registers a goal request for data recording. Rejects the request if
        the recording is already active.

        Keyword arguments:
        goal: data_collection_msgs.msg.DataRecordingRequest

        """
        if self.recording_data:
            self.get_logger().warn('Another recording is already ongoing; rejecting recording request')
            return
        self.get_logger().warn('Received new recording request')
        self.data_recording_request = data_recording_request
        self.recording_data = True

    def record_data_cancel_cb(self, msg: Empty):
        """Cancels an ongoing data recording. Rejects the request if there is no
        ongoing data recording process.

        Keyword arguments:
        msg: std_msgs.msg.Empty

        """
        if not self.recording_data:
            self.get_logger().warn('No ongoing data recording; nothing to cancel')
            return
        self.get_logger().info('Cancel request received')
        self.cancel_data_recording = True

def main(args=None):
    rclpy.init(args=args)
    collection_interface = DataCollectionInterface()

    rate = collection_interface.create_rate(5, collection_interface.get_clock())
    rate_thread = threading.Thread(target=rclpy.spin, args=(collection_interface,), daemon=True)
    rate_thread.start()

    data_recording_thread = threading.Thread(target=collection_interface.handle_data_recording, daemon=True)
    data_recording_thread.start()

    try:
        while rclpy.ok():
            rate.sleep()
    except:
        pass

    print('Destroying data recording node')
    collection_interface.running = False
    time.sleep(0.5)
    collection_interface.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
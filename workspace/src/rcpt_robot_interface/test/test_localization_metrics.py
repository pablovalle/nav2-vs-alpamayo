"""Repeated launch shutdown signals must not corrupt the recorded scan archive."""
import os
import signal

import numpy as np
import rclpy

from rcpt_robot_interface.localization_metrics import Metrics


def test_shutdown_signal_during_compression_keeps_complete_archive(tmp_path,monkeypatch):
    output=tmp_path/'localization.csv'
    monkeypatch.setenv('ROS_LOG_DIR',str(tmp_path/'ros'))
    rclpy.init(args=['--ros-args','-p','output_file:='+str(output)])
    node=Metrics()
    node.scans=[(index+1,index+2,np.full(720,1.+index/100.,dtype=np.float32)) for index in range(50)]
    compress=np.savez_compressed
    def interrupted(*args,**kwargs):
        os.kill(os.getpid(),signal.SIGINT)
        return compress(*args,**kwargs)
    monkeypatch.setattr(np,'savez_compressed',interrupted)
    previous=signal.getsignal(signal.SIGINT)
    try:
        node.destroy_node()
        assert signal.getsignal(signal.SIGINT)==previous
        assert not output.with_suffix('.scans.partial.npz').exists()
        with np.load(output.with_suffix('.scans.npz')) as archive:
            np.testing.assert_array_equal(archive['ranges'],np.stack([r[2] for r in node.scans]))
            np.testing.assert_array_equal(archive['stamp_ns'],np.arange(1,51))
    finally:rclpy.try_shutdown()

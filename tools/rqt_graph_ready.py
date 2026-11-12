"""Refresh the original rqt_graph plugin after ROS discovery."""
from python_qt_binding.QtCore import QTimer
from rqt_graph.ros_graph import RosGraph
from rqt_graph.main import main
original=RosGraph.__init__
def initialize(self,context):
    original(self,context)
    self.discovery_timer=QTimer(self._widget);self.discovery_timer.timeout.connect(self._update_rosgraph);self.discovery_timer.start(3000)
    self._widget.setMinimumSize(1300,750)
RosGraph.__init__=initialize
main()

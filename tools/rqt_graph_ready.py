"""Refresh the original rqt_graph plugin after ROS discovery."""
import os
from pathlib import Path
from python_qt_binding.QtCore import QTimer
from rqt_graph.ros_graph import RosGraph
from rqt_graph.main import main
original=RosGraph.__init__
def initialize(self,context):
    original(self,context)
    def refresh():
        self._update_rosgraph()
        target=os.environ.get('RQT_GRAPH_DOT_PATH')
        if target and self._current_dotcode:
            output=Path(target);output.parent.mkdir(parents=True,exist_ok=True);output.write_text(self._current_dotcode)
    self.discovery_timer=QTimer(self._widget);self.discovery_timer.timeout.connect(refresh);self.discovery_timer.start(3000)
    self._widget.setMinimumSize(1300,750)
RosGraph.__init__=initialize
main()

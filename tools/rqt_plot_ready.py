"""Retry initial topic subscription after ROS discovery has populated the graph."""
from python_qt_binding.QtCore import QTimer
from rclpy.parameter import Parameter
from rqt_plot.plot import Plot
from rqt_plot.main import main
original=Plot.__init__
def initialize(self,context):
    original(self,context)
    self._node.set_parameters([Parameter('use_sim_time',value=True)])
    initialized=[False]
    def retry():
        now=self._node.get_clock().now().nanoseconds*1e-9
        if now<=0:return
        if not initialized[0]:
            self._widget.clean_up_subscribers()
            self._widget._start_time=now
            self._data_plot.set_xlim([0,60.0])
            initialized[0]=True
        for topic in self._args.topics:
            if topic not in self._widget._rosdata:self._widget.add_topic(topic)
        self._data_plot.autoscroll(False)
        self._data_plot.set_autoscale(x=False)
        self._data_plot.set_xlim([0,65.0])
        backend=self._data_plot._data_plot_widget
        if hasattr(backend,'_canvas'):
            ax=backend._canvas.axes
            ax.set_xlabel('Elapsed simulation time (s)')
            ax.set_ylabel('x, y (m); u, v (m/s); r (rad/s)')
            backend._canvas.draw_idle()
    self.discovery_timer=QTimer(self._widget);self.discovery_timer.timeout.connect(retry);self.discovery_timer.start(2000)
Plot.__init__=initialize
main()

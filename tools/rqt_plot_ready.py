"""Run the original rqt_plot with discovery retry and message-stamp time origin.

ROS bag wall-clock time and a simulator message header can use different epochs.
Only the horizontal time origin is aligned; received field values stay unchanged.
"""
import json,math,os
from pathlib import Path
from python_qt_binding.QtCore import QTimer
from rclpy.parameter import Parameter
from rqt_plot.plot import Plot
from rqt_plot.rosplot import ROSData
from rqt_plot.main import main

original_plot_init=Plot.__init__
original_callback=ROSData._ros_cb
xmax=float(os.environ.get('RQT_X_MAX','170'))
ymin=float(os.environ.get('RQT_Y_MIN','-4.5'));ymax=float(os.environ.get('RQT_Y_MAX','2.0'))
plot_title=os.environ.get('RQT_PLOT_TITLE','Keyboard driving: actual ROS bag replay')
origin={'stamp':None,'last_stamp':None,'message_callbacks':0,'restart_required':False}

def message_callback(self,message):
    if hasattr(message,'header'):
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        if origin['stamp'] is None:origin['stamp']=stamp
        self.start_time=origin['stamp']
        origin['last_stamp']=stamp;origin['message_callbacks']+=1
    return original_callback(self,message)
ROSData._ros_cb=message_callback

def initialize(self,context):
    original_plot_init(self,context)
    self._node.set_parameters([Parameter('use_sim_time',value=True)])
    self._widget.setMinimumSize(1360,790)
    diagnostic=Path(os.environ.get('RQT_DIAGNOSTIC_PATH','/work/generated/rqt_plot_diagnostics.json'));diagnostic.parent.mkdir(parents=True,exist_ok=True)
    def retry():
        for topic in self._args.topics:
            if topic not in self._widget._rosdata:self._widget.add_topic(topic)
        self._widget.pause_button.setChecked(False);self._widget.enable_timer(bool(self._widget._rosdata))
        self._data_plot.autoscroll(False);self._data_plot.set_autoscale(x=False,y=False)
        self._data_plot.set_xlim([0,xmax]);self._data_plot.set_ylim([ymin,ymax])
        backend=self._data_plot._data_plot_widget
        if hasattr(backend,'_canvas'):
            ax=backend._canvas.axes;ax.set_xlabel('Elapsed message time (s)');ax.set_ylabel('x,y [m]; u,v [m/s]; r [rad/s]');ax.set_title(plot_title)
            backend._canvas.figure.subplots_adjust(left=.075,right=.985,bottom=.105,top=.94)
            backend._canvas.draw_idle()
        curves={}
        for name,curve in self._data_plot._curves.items():
            x=curve['x'];y=curve['y'];curves[name]={'points':len(x),'first_x':float(x[0]) if len(x) else None,'last_x':float(x[-1]) if len(x) else None,'minimum_y':float(min(y)) if len(y) else None,'maximum_y':float(max(y)) if len(y) else None}
        curve_output=os.environ.get('RQT_CURVE_DATA_PATH')
        if curve_output:
            curve_path=Path(curve_output);curve_path.parent.mkdir(parents=True,exist_ok=True)
            curve_path.write_text(json.dumps({'source':'Original rqt_plot DataPlot buffers','time_origin':dict(origin),'curves':{name:{'x':curve['x'].tolist(),'y':curve['y'].tolist()} for name,curve in self._data_plot._curves.items()}},indent=2))
        diagnostic.write_text(json.dumps({'time_origin':dict(origin),'subscribed_topics':list(self._widget._rosdata),'actual_plugin_curves':curves,'horizontal_axis':'received header.stamp minus first received header.stamp','vertical_values':'unchanged original ROSData field extraction','view_limits':{'x':[0,xmax],'y':[ymin,ymax]},'note':'Display limits only change the view; original messages and exported curve values are preserved.'},indent=2))
    self.discovery_timer=QTimer(self._widget);self.discovery_timer.timeout.connect(retry);self.discovery_timer.start(1000)
Plot.__init__=initialize
main()

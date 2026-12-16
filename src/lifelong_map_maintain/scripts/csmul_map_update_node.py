#!/usr/bin/env python3
"""External-pose CSMUL map-monitoring reconstruction (not full CSMUL localization)."""
import copy
import json
import math
import threading
import time
import numpy as np
import rospy
import tf2_ros
from tf.transformations import euler_from_quaternion
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from csmul_core import MapUpdater


def yaw(q): return euler_from_quaternion([q.x,q.y,q.z,q.w])[2]


class Node:
    def __init__(self):
        self.lock=threading.Lock(); self.model=None; self.count=0; self.tf_failures=0
        self.buffer=tf2_ros.Buffer(); self.listener=tf2_ros.TransformListener(self.buffer)
        self.pub=rospy.Publisher('/processed_map',OccupancyGrid,queue_size=1,latch=True)
        self.diag=rospy.Publisher('/map_updater/diagnostics',String,queue_size=100)
        rospy.Subscriber('/map',OccupancyGrid,self.initialize,queue_size=1)
        rospy.Subscriber('/scan',LaserScan,self.scan,queue_size=10)

    def initialize(self,msg):
        with self.lock:
            if self.model is not None:return
            self.template=copy.deepcopy(msg)
            grid=np.array(msg.data).reshape(msg.info.height,msg.info.width)
            grid=np.where(grid<0,-1,np.where(grid>=65,100,0))
            self.model=MapUpdater(grid,msg.info.resolution,**{k:rospy.get_param('~'+k,v) for k,v in
                dict(views=5,beta=2/3,alpha=.2,tolerance_cells=2,min_translation=.2,min_rotation=.1745329252).items()})
            self.pub.publish(msg)

    def scan(self,msg):
        with self.lock:
            if self.model is None:return
            start=time.perf_counter()
            try:
                transform=self.buffer.lookup_transform(self.template.header.frame_id,msg.header.frame_id,msg.header.stamp,rospy.Duration(.2)).transform
            except (tf2_ros.LookupException,tf2_ros.ConnectivityException,tf2_ros.ExtrapolationException):
                self.tf_failures+=1;return
            origin=self.template.info.origin; a=yaw(origin.orientation)
            dx=transform.translation.x-origin.position.x;dy=transform.translation.y-origin.position.y
            pose=(math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy,yaw(transform.rotation)-a)
            result=self.model.update(pose,msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max)
            if result is None:return
            self.count+=1
            out=copy.deepcopy(self.template);out.header.stamp=msg.header.stamp;out.data=self.model.grid.ravel().tolist();self.pub.publish(out)
            result.update(processed_scans=self.count,stamp=msg.header.stamp.to_sec(),detect_ms=(time.perf_counter()-start)*1000,tf_failures=self.tf_failures)
            self.diag.publish(String(data=json.dumps(result)))


if __name__=='__main__':
    rospy.init_node('csmul_map_update');Node();rospy.spin()

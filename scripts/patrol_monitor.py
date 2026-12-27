"""WSLg live monitor. Read ROS telemetry and send task commands only."""
import json
import math
import sys
import time
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QApplication, QWidget, QPushButton
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path as Plan


class Monitor(QWidget):
    def __init__(self,node):
        super().__init__()
        self.node = node
        self.setWindowTitle("Warehouse  /  Ackermann   •   ROS 2 Humble")
        self.setFixedSize(950,570)
        screen = QApplication.primaryScreen().availableGeometry()
        self.move(max(0,screen.width()-965),max(0,screen.height()-615))
        self.setStyleSheet("background:#102334; color:#f4f8fc")
        self.scene = json.loads((Path(__file__).resolve().parents[1]/'maps/warehouse.json').read_text())
        self.history, self.plan, self.lidar = [], [], []
        self.latest, self.received = None, 0
        self.commands = node.create_publisher(String,'/patrol/control',5)
        node.create_subscription(String,'/patrol/state',self.status,5)
        node.create_subscription(Plan,'/plan',self.planned,qos_profile_sensor_data)
        node.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.buttons = {}
        for i, (cmd, title) in enumerate([('pause','Pause'),('resume','Resume'),('home','Return home'),('cancel','Cancel')]):
            btn = QPushButton(title,self)
            btn.setGeometry(664+(i%2)*134,447+(i//2)*51,123,40)
            btn.setStyleSheet("QPushButton {border:1px solid #55869a;border-radius:5px;background:#25465c;font-size:14px}"
                              "QPushButton:hover {background:#206f80} QPushButton:disabled {color:#648599}")
            btn.clicked.connect(lambda checked,k=cmd:self.commands.publish(String(data=k)))
            self.buttons[cmd] = btn
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.pump)
        self.timer.start(40)

    def pump(self):
        for _ in range(14):
            rclpy.spin_once(self.node,timeout_sec=0.)
        self.update()

    def status(self,msg):
        self.latest = json.loads(msg.data)
        self.received = time.monotonic()
        xy = self.latest[3:5]
        if not self.history or math.dist(self.history[-1],xy)>.025:
            self.history.append(xy)

    def planned(self,msg):
        self.plan = [(p.pose.position.x,p.pose.position.y) for p in msg.poses]

    def scan(self,msg):
        if not self.latest:
            return
        x,y,yaw = self.latest[3:6]
        x += .30*math.cos(yaw)
        y += .30*math.sin(yaw)
        self.lidar = []
        for i,r in enumerate(msg.ranges):
            a = yaw+msg.angle_min+i*msg.angle_increment
            if msg.range_min<r<msg.range_max:
                self.lidar.append((x+r*math.cos(a),y+r*math.sin(a)))

    def paintEvent(self,_):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        def label(x,y,s,size=11,color='#eaf6ff',weight=QFont.Normal):
            p.setPen(QColor(color))
            p.setFont(QFont('DejaVu Sans',size,weight))
            p.drawText(x,y,str(s))
        def pt(x,y):
            return QPointF(20+31*(x+5),60+31*(12-y))
        def rect(x,y,w,h):
            return QRectF(pt(x-w/2,y+h/2),pt(x+w/2,y-h/2))
        label(20,36,'01    WAREHOUSE   /   INSPECTION',14,'#5be1ca',QFont.Bold)
        label(665,36,'LIVE TELEMETRY',12,'#91aabc',QFont.Bold)
        p.fillRect(20,60,620,465,QColor('#ecf2f3'))
        for box in self.scene['boxes']:
            color = '#c48849' if box['name'].startswith('crate') else '#516878'
            p.fillRect(rect(*box['center'][:2],*box['size'][:2]),QColor(color))
        current = self.latest[1] if self.latest else -1
        for i,(name,x,y,_) in enumerate(self.scene['stations']):
            q = pt(x,y)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor('#fcbd48' if i==current else '#bbded6'))
            p.drawEllipse(q,14,14)
            label(int(q.x()-len(name)*4),int(q.y()+4),name,9,'#0e2539',QFont.Bold)
        for line,color in ((self.plan,'#1676de'),(self.history,'#009b83')):
            if len(line)>1:
                p.setPen(QPen(QColor(color),3))
                p.drawPolyline(QPolygonF([pt(*v) for v in line]))
        p.setPen(QPen(QColor('#ec4d37'),2.4))
        for v in self.lidar:
            p.drawPoint(pt(*v))
        label(20,552,'Laser returns',10,'#ff8468')
        label(155,552,'Nav2 plan',10,'#70baff')
        label(275,552,'AMCL + EKF trail',10,'#5be1ca')
        label(532,552,'20 x 15 m',10,'#91aabc')
        fresh = self.latest and time.monotonic()-self.received < 1.
        for k,b in self.buttons.items():
            b.setEnabled(bool(fresh and (k!='resume' or self.latest[2]=='PAUSED')))
        if self.latest is None:
            label(665,85,'Checking sensors ...')
            return
        t,i,mode,x,y,yaw,v,u,s,a,gap,cbf,gate,chassis,_ = self.latest
        p.save()
        p.translate(pt(x,y))
        p.rotate(-math.degrees(yaw))
        p.fillRect(QRectF(-5,-11,31,22),QColor('#092636'))
        p.fillRect(QRectF(18,-8,5,16),QColor('#ffc651'))
        p.restore()
        label(665,88,self.scene['stations'][i][0]+'   /   '+mode,15,'#ffc651',QFont.Bold)
        label(665,119,f'Sim {t:.1f} s' if fresh or mode in ('DOCKED','FAILED','CANCELED') else 'Telemetry stopped' ,11,'#91aabc')
        gap_text = f'{gap:+.3f} m' if gap!='' else '—'
        for j,(key,val) in enumerate([('Nav request',f'{v:.3f} m/s'),('QP output',f'{u:.3f} m/s'),
               ('Measured',f'{s:.3f} m/s'),('Steering',f'{math.degrees(a):+.1f} deg'),
               ('Guard gap',gap_text),('CBF',cbf),('LiDAR gate',gate),('Chassis',chassis)]):
            label(665,165+j*34,key,10,'#92b2c5')
            label(777,165+j*34,val,10,'#5be1ca' if j in (1,2,5) else '#eaf6ff')
        label(665,425,'Guard gap includes braking reserve',9,'#91aabc')


if __name__=='__main__':
    app = QApplication(sys.argv)
    rclpy.init(args=[])
    node = Node('patrol_monitor')
    monitor = Monitor(node)
    monitor.show()
    app.exec_()
    node.destroy_node()
    rclpy.try_shutdown()

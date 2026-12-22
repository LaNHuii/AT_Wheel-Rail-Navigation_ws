import sqlite3
import struct
import subprocess
import tempfile
from pathlib import Path
import unittest
import numpy as np
import yaml
from ambiguity_review import classify
from replan_audit import envelope,obstacle,search
from field_quality import inspect_bag
from wr_person_following.follow_logic import PersonFollowLogic,FollowInputs,TARGET_TRACKED


class Checks(unittest.TestCase):
    def test_anchor_selection(self):
        pair=np.array([[0.,0.],[4.,0.]])
        for x,r,label in [(0,.2,'forward'),(4,.2,'reverse'),(2,2,'ambiguous'),(2,1,'inconsistent')]:
            self.assertEqual(classify(pair,np.array([x,0]),r),label)
        with self.assertRaises(ValueError):
            classify(pair,np.array([np.nan,0]),.2)

    def test_rotation_envelope(self):
        half=np.array([.46,.4])
        for deg in (0,2,8,70,90):
            bound=envelope(half,deg)
            for t in np.linspace(0,np.deg2rad(deg),100):
                self.assertTrue(np.all(half*np.cos(t)+half[::-1]*np.sin(t)<=bound+1e-10))

    def test_replan_without_clearing(self):
        g=np.full((100,60),254,np.uint8)
        origin=np.zeros(2)
        g[30,8]=205
        layer=obstacle(g,origin,np.array([5.,3.]),.25)
        self.assertEqual(layer[30,8],205)
        self.assertEqual(g[50,30],254)
        def plan(x):
            return search(layer,origin,0.,np.array([.46,.40]),.05,np.array([x,3.]),np.array([9.,3.]))
        self.assertIsNone(plan(-.1))
        self.assertIsNone(plan(10.))
        p=plan(1.)
        self.assertGreater(abs(p[:,1]-3.).max(),.65)
        layer[50,:]=205
        self.assertIsNone(plan(1.))

    def test_compressed_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            db=sqlite3.connect(folder/'a.db3')
            db.executescript('CREATE TABLE topics(id,name,type); CREATE TABLE messages(id,topic_id,timestamp,data);')
            for idx,name,kind in [(1,'/livox/lidar','PointCloud2'),(2,'/livox/imu','Imu')]:
                db.execute('insert into topics values(?,?,?)',(idx,name,'sensor_msgs/msg/'+kind))
                for j in range(5):
                    buf=struct.pack('<4sii',b'\x00\x01',10,j*5000000)
                    db.execute('insert into messages values(?,?,?,?)',(j*2+idx,idx,0,buf))
            db.commit()
            db.close()
            subprocess.run(['zstd','-q',str(folder/'a.db3'),'-o',str(folder/'a.db3.zstd')],check=True)
            meta=dict(storage_identifier='sqlite3',compression_mode='file',message_count=10,
                      relative_file_paths=['a.db3.zstd'])
            (folder/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information':meta}))
            self.assertFalse(inspect_bag(folder)['issues'])
            self.assertIn('missing /tf_static',inspect_bag(folder,True)['issues'])

    def test_one_million_control_ticks(self):
        logic=PersonFollowLogic()
        logic.start()
        d=FollowInputs(0.,chassis_ok=True,safety_fresh=True,binding_id=7,
                       target_session_id=4,position_x=1.,nearest_body_distance=1.)
        moving=0
        for i in range(1_000_000):
            k=i%100
            d.now=i*.05
            d.observation_ns=(i+1)*50000000
            d.target_state=TARGET_TRACKED if k!=10 else 2
            d.binding_id=8 if k==11 else 7
            d.safety_fresh=k!=30
            d.emergency_stop=k==60
            d.chassis_ok=k!=80
            o=logic.update(d)
            if k in (10,11,12,13,30,60,80):
                self.assertEqual((o.vx,o.vy,o.wz),(0.,0.,0.))
            moving+=o.vx>0
        self.assertEqual(moving,930000)


if __name__=='__main__':
    unittest.main()

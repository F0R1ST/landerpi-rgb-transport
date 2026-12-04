import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from corridor.grid import Grid, Corridor, mask_corridor
from corridor.footprint_clearance import clear_footprint_unknown
from corridor.settings import Settings


class FootprintClearingTests(unittest.TestCase):
    def grid(self,yaw=0.):
        return Grid(40,40,.05,-1.,-1.,yaw,(-1,)*1600)

    def test_clears_only_unknown_squares_intersecting_current_footprint(self):
        g=self.grid();out=clear_footprint_unknown(g,(0,0,0),(.34,.24))
        self.assertEqual(out.value_at(0,0),0)
        self.assertEqual(out.value_at(-.17,-.12),0)
        self.assertEqual(out.value_at(-.3,0),-1)
        self.assertEqual(out.value_at(.3,0),-1)
        self.assertEqual(out.value_at(0,.2),-1)
        self.assertTrue(all(v==-1 for v in g.data))

    def test_measured_obstacles_and_other_costs_never_erased(self):
        g=self.grid();data=list(g.data)
        for col,v in ((18,100),(19,99),(20,50),(21,0)):data[20*40+col]=v
        g=Grid(40,40,.05,-1,-1,0,tuple(data));out=clear_footprint_unknown(g,(0,0,0),(.34,.24))
        for i,v in enumerate(g.data):
            if v!=-1:self.assertEqual(out.data[i],v)

    def test_rotation_and_map_rotation_do_not_create_a_disk(self):
        g=self.grid();out=clear_footprint_unknown(g,(0,0,math.pi/2),(.5,.1))
        self.assertEqual(out.value_at(0,.2),0)
        self.assertEqual(out.value_at(.2,0),-1)
        g=self.grid(math.pi/2);pose=(*g.world(20,20),math.pi/2)
        out=clear_footprint_unknown(g,pose,(.5,.1))
        self.assertEqual(out.data[20*40+24],0)
        self.assertEqual(out.data[24*40+20],-1)

    def test_corridor_boundary_overrides_body_clearing(self):
        g=clear_footprint_unknown(self.grid(),(0,0,0),(.34,.24))
        out=mask_corridor(g,Corridor(0,0,0,3,.07,.5),unknown_lethal=False)
        self.assertEqual(out.value_at(0,.1),100)

    def test_opt_in_and_invalid_geometry(self):
        self.assertFalse(Settings().footprint_unknown_clearing)
        with self.assertRaises(ValueError):Settings.from_dict({'footprint_unknown_clearing':True})
        with self.assertRaises(ValueError):clear_footprint_unknown(self.grid(),(0,0,float('nan')),(.34,.24))

    def test_stale_pose_does_not_clear_map_and_original_map_is_preserved(self):
        from test_visual_navigation import load_coordinator
        module=load_coordinator();n=module.CorridorNode.__new__(module.CorridorNode)
        n.cfg=Settings.from_dict({'footprint_unknown_clearing':True,
            'live_costmap_navigation':True,'robot_length':.3,'robot_width':.2,'clearance_margin':.02})
        n.grid=self.grid();n.map_msg=NS(data=list(n.grid.data));n.map_pub=Mock()
        n.lane=Corridor(0,0,0,3,1,.5);n.get_logger=Mock()
        n.pose=Mock(side_effect=ValueError('stale TF'))
        n.publish_map()
        self.assertEqual(n.map_pub.publish.call_args.args[0].data,
                         list(mask_corridor(n.grid,n.lane,unknown_lethal=False).data))
        n.pose=Mock(return_value=(0,0,0));n.publish_map()
        self.assertEqual(n.map_pub.publish.call_args.args[0].data[20*40+20],0)
        self.assertTrue(all(v==-1 for v in n.grid.data))
        self.assertTrue(all(v==-1 for v in n.map_msg.data))

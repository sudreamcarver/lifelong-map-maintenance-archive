import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/lifelong_map_maintain/scripts'))
from csmul_core import MapUpdater, vote
class Tests(unittest.TestCase):
 def test_threshold_and_weight(self):
  self.assertEqual(vote([1,1,0],[1,1,1],0),0)
  self.assertEqual(vote([1,1,1],[.8,.8,.8],0),1)
  self.assertEqual(vote([0,0,0],[1,1,1],1),0)
 def test_add_and_missing(self):
  m=MapUpdater(np.zeros((12,12)),1,views=3,min_translation=0,min_rotation=0,tolerance_cells=0)
  for _ in range(2):m.update((1.5,5.5,0),[5],0,1,.1,10)
  self.assertEqual(m.grid[5,6],0)
  m.update((1.5,5.5,0),[5],0,1,.1,10)
  self.assertEqual(m.grid[5,6],100)
  for _ in range(4):m.update((1.5,5.5,0),[float('nan')],0,1,.1,10)
  self.assertEqual(m.grid[5,6],100)
 def test_removal(self):
  g=np.zeros((12,12));g[5,4]=100
  m=MapUpdater(g,1,views=3,min_translation=0,min_rotation=0,tolerance_cells=0)
  for _ in range(3):m.update((1.5,5.5,0),[7],0,1,.1,10)
  self.assertEqual(m.grid[5,4],0)
 def test_occluded_cell_not_cleared(self):
  g=np.zeros((12,12));g[5,8]=100
  m=MapUpdater(g,1,views=3,min_translation=0,min_rotation=0,tolerance_cells=0)
  for _ in range(4):m.update((1.5,5.5,0),[3],0,1,.1,10)
  self.assertEqual(m.grid[5,8],100)
 def test_unknown_preserved(self):
  g=np.zeros((12,12));g[5,6]=-1
  m=MapUpdater(g,1,views=3,min_translation=0,min_rotation=0,tolerance_cells=0)
  for _ in range(4):m.update((1.5,5.5,0),[5],0,1,.1,10)
  self.assertEqual(m.grid[5,6],-1)
 def test_stationary_not_multiple_views(self):
  m=MapUpdater(np.zeros((12,12)),1)
  m.update((1.5,5.5,0),[5],0,1,.1,10)
  self.assertIsNone(m.update((1.5,5.5,0),[5],0,1,.1,10))
if __name__=='__main__':unittest.main()

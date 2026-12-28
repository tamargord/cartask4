import unittest
from autonomy import bend_preview


class PreviewTests(unittest.TestCase):
    def test_two_edges_must_turn_together(self):
        rows = [[-.35-.025*i, .35-.025*i] for i in range(11)]
        self.assertEqual(bend_preview(rows,0,.64),0)
        rows = [[-.35-.003*i*i, .35-.003*i*i] for i in range(11)]
        self.assertLess(bend_preview(rows,0,.64),0)
        self.assertGreater(bend_preview([[-b,-a] for a,b in rows],0,.64),0)
        self.assertEqual(bend_preview([[a,.35] for a,b in rows],0,.64),0)
        self.assertEqual(bend_preview(rows,.2,.64),0)
        self.assertEqual(bend_preview(rows[:5],0,.64),0)
        rows[3].append(.9)
        self.assertEqual(bend_preview(rows,0,.64),0)

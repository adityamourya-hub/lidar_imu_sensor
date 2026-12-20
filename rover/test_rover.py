import unittest
from control import Controller, STOP
from run import decode


class Tests(unittest.TestCase):
    def setUp(self):
        self.c = Controller()
        for a in range(360):
            self.c.point(1, a, 1000)

    def hits(self, d, n=6):
        for a in range(n):
            self.c.point(1.01, 359-a, d)
        return self.c.command(1.01)

    def test_window_and_revisit(self):
        self.assertEqual(self.hits(300, 1)[0], "CRUISE")
        self.assertEqual(self.hits(300, 5)[0], "PIVOT")
        self.assertEqual(self.c.command(1.10)[0], "PIVOT")
        self.assertEqual(self.c.command(1.20), STOP)

    def test_window_expires(self):
        self.hits(100, 2)
        self.c.point(1.04, 0, 100)
        self.assertEqual(self.c.command(1.04)[0], "CRUISE")

    def test_turn_right(self):
        self.c.point(1, -65, 500)
        self.assertEqual(self.hits(550), ("SWERVE", .55, .30))

    def test_rear(self):
        self.c.point(1, 179, 300)
        self.assertEqual(self.hits(100), STOP)

    def test_escape(self):
        self.assertEqual(self.hits(100, 3)[0], "BACKUP")
        for a in range(360):
            self.c.point(1.27, a, 1000)
        self.assertEqual(self.c.command(1.27)[0], "PIVOT")

    def test_node(self):
        self.assertEqual(decode(bytes([6, 1, 45, 160, 15])), (90, 1000))
        with self.assertRaises(ValueError):
            decode(bytes(5))

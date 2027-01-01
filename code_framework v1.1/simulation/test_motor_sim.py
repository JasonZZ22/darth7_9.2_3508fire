import unittest
from motor_sim import Simulation, State


class SimulationTest(unittest.TestCase):
    def test_independent(self):
        s = Simulation()
        self.assertTrue(s.request(1, 30, 400))
        self.assertFalse(s.request(1, 20))
        self.assertTrue(s.request(2, -15, 800))
        s.tick(400)
        self.assertEqual(s.status(1)['angle_deg'], 30)
        self.assertFalse(s.status(1)['busy'])
        self.assertEqual(s.status(2)['angle_deg'], -7.5)
        self.assertEqual(s.state, State.RUNNING)
        s.tick(500)
        self.assertEqual(s.state, State.DONE)
        self.assertEqual(s.status(2)['angle_deg'], -15)

    def test_disconnect(self):
        s = Simulation()
        s.request(1, 20)
        s.tick(500)
        s.set_online(2, False)
        self.assertFalse(s.reset())
        s.set_online(2, True)
        self.assertFalse(s.request(1, 15))
        self.assertTrue(s.reset())
        s.tick(3000)
        self.assertEqual(s.status(1)['angle_deg'], 10)
        self.assertEqual(s.state, State.IDLE)

    def test_invalid(self):
        s = Simulation()
        for args in [(3, 1), (1, 0), (2, 361), (1, float('nan')), (2, 1, 0)]:
            with self.assertRaises(ValueError):
                s.request(*args)
        self.assertEqual(s.state, State.IDLE)


if __name__ == '__main__':
    unittest.main()

import unittest
import numpy as np
from mpc_obstacle_avoidance import ModelPredictiveControl as Avoidance
from mpc_parking import ModelPredictiveControl as Parking
from sim2d import simulate


class MPCTest(unittest.TestCase):
    def test_import_and_center_cost(self):
        controller = Avoidance()
        self.assertTrue(np.isfinite(controller.obstacle_cost(controller.x_obs, controller.y_obs)))

    def test_kinematics(self):
        for cls in (Avoidance, Parking):
            controller = cls()
            state = controller.plant_model([0, 0, 0, 2], 0.2, 0, 0.4)
            self.assertAlmostEqual(state[0], 0.4)
            self.assertAlmostEqual(state[2], 2 * np.tan(0.4) / 2.5 * 0.2)

    def test_headless_bounded_controls(self):
        for cls in (Avoidance, Parking):
            states, controls, predictions = simulate(cls(), steps=3)
            self.assertEqual(states.shape, (4, 4))
            self.assertEqual(len(predictions), 4)
            self.assertTrue(np.isfinite(states).all())
            self.assertTrue((abs(controls[:, 0]) <= 1.00001).all())
            self.assertTrue((abs(controls[:, 1]) <= 0.80001).all())


if __name__ == "__main__":
    unittest.main()

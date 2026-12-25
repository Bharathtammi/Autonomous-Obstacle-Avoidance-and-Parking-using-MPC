import numpy as np
from sim2d import sim_run

# Simulator options.
options = {}
options['FIG_SIZE'] = [8,8]
options['OBSTACLES'] = True

class ModelPredictiveControl:
    def __init__(self):
        self.horizon = 15
        self.dt = 0.2

        # Reference or set point the controller will achieve.
        self.reference1 = [10, 0, 0]
        self.reference2 = None

        self.x_obs = 5
        self.y_obs = 0.1
    
    # Bycycle model kinematics
    def plant_model(self, prev_state, dt, pedal, steering):
        x_t = prev_state[0]
        y_t = prev_state[1]
        psi_t = prev_state[2]
        v_t = prev_state[3]

        beta = steering
        a_t = pedal

        # New states
        x_dot = v_t*np.cos(psi_t) 
        y_dot = v_t*np.sin(psi_t)
        psi_dot = v_t * np.tan(beta) / 2.5
        v_dot = a_t

        x_t += x_dot*dt
        y_t += y_dot*dt
        psi_t += psi_dot*dt
        v_t += v_dot*dt - v_t/25.0

        return [x_t, y_t, psi_t, v_t]

    def cost_function(self,u, *args):
        state = args[0]
        ref = args[1]
        cost = 0.0

        for k in range(0, self.horizon):
            state = self.plant_model(state, self.dt, u[k*2], u[k*2+1])

            cost += (ref[0] - state[0])**2
            cost += (ref[1] - state[1])**2
            angle_error = np.arctan2(np.sin(ref[2] - state[2]), np.cos(ref[2] - state[2]))
            cost += angle_error**2
            cost += self.obstacle_cost(state[0], state[1])
        return cost

    def obstacle_cost(self, x, y):
        distance = (x-self.x_obs)**2 + (y-self.y_obs)**2
        distance = np.sqrt(distance)
        if (distance > 2): #2m
            return 15
        else:
            return 30 / max(distance, 1e-3)

if __name__ == "__main__":
    import argparse
    from sim2d import simulate
    parser = argparse.ArgumentParser(description="MPC 2D simulation")
    parser.add_argument("--steps", type=int, default=250)
    parser.add_argument("--headless", action="store_true", help="run without the animation")
    args = parser.parse_args()
    if args.headless:
        states, _, _ = simulate(ModelPredictiveControl(), steps=args.steps)
        print(f"Simulated {args.steps} steps; final state: {states[-1].round(3).tolist()}")
    else:
        sim_run(options, ModelPredictiveControl, steps=args.steps)


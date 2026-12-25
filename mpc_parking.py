import numpy as np
from sim2d import sim_run

# Simulator options.
options = {}
options['FIG_SIZE'] = [8,8]
options['OBSTACLES'] = False

class ModelPredictiveControl:
    def __init__(self):
        self.horizon = 40
        self.dt = 0.2

        # Reference or set point the controller will achieve.
        self.reference1 = [10, 10, 0]
        self.reference2 = [10, 2, 3.14/2]

    def plant_model(self,prev_state, dt, pedal, steering):
        x_t = prev_state[0]
        y_t = prev_state[1]
        psi_t = prev_state[2]
        v_t = prev_state[3]

        beta = steering
        a_t = pedal
        v_t_1 = v_t + a_t*dt - v_t/25.0


        # New states
        x_dot = v_t*np.cos(psi_t) 
        y_dot = v_t*np.sin(psi_t)
        psi_dot = v_t * np.tan(beta) / 2.5


        x_t += x_dot*dt
        y_t += y_dot*dt
        psi_t += psi_dot*dt

        return [x_t, y_t, psi_t, v_t_1]

    def cost_function(self,u, *args):
        state = args[0]
        ref = args[1]
        cost = 0.0

        for k in range(0, self.horizon):
            v_start = state[3]
            state = self.plant_model(state, self.dt, u[k*2], u[k*2+1])

            cost += abs(ref[0] - state[0])**2
            cost += abs(ref[1] - state[1])**2
            # Angle cost 
            angle_error = np.arctan2(np.sin(ref[2] - state[2]), np.cos(ref[2] - state[2]))
            cost += angle_error**2
            # Acceleration cost  # customer may sometimes tell that the car is hard on them while stopping or somehting, so we can play with acceleration cost here in this case.
            cost += (state[3] - v_start)**2*100
            # We can also add sterring input if you want the car parking placement to be precise.
            # If you dont have this, you can see that car is not perfectly parked thats because we need slow accelration. but you can mititgat that witht the steering input cost maybe.
            # cost += u[k*2+1]**2*self.dt*100
        return cost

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

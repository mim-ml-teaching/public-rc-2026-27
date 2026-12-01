# LQR control

<script type="text/javascript"
src="https://cdnjs.cloudflare.com/ajax/libs/mathjax/2.7.3/MathJax.js?config=TeX-AMS-MML_HTMLorMML">
</script>

In [Lab 8](../lab8-public/lab8.md) you found equilibria for a pendulum:

$$\ddot\theta=-\sin\theta-\delta\dot\theta.$$

Now give the pendulum a motor:

$$\ddot\theta=-\sin\theta-\delta\dot\theta+u.$$

Here *u* is the motor torque in normalised units and δ is the damping coefficient.

Can you choose the motor torque so that the pendulum stays upright?
We start with this simpler task.
Then we move to balancing a pole on a cart.

## A pendulum with a motor

### Phase space intuitions

Imagine someone gives you a single frame of a video in which the pendulum points perfectly straight up.
Your hand is on the motor control.
Which way should you turn it?

Play the film for one more frame.
If the pendulum was sweeping clockwise through upright, you should have run the motor counterclockwise.
If the pendulum was sweeping counterclockwise, you should have run the motor the other way.
What was missing from that one frame?

We could see the angle, but we did not know the angular velocity.
This is one of the reasons people prefer to use phase space to analyse systems.
If you need a refresher on phase space, take a look at this [3Blue1Brown video](https://www.youtube.com/watch?v=p_di4Zn4wz4&t=957s).

To strengthen our understanding of numerical integration and phase space, let's implement a simulation ourselves.
From the lab directory, use a Python environment with NumPy and Matplotlib:

```sh
python pendulum_integration.py
```

The blue bob on the left and the blue point on the right show the same pendulum at the same instant.
The numerical integration scheme is not yet implemented, so nothing will happen yet after you choose initial conditions and press **Release**.

Open [pendulum_integration.py](pendulum_integration.py) and complete `step(theta, omega, dt)`.
Run the visualisation again for various initial conditions.
You might want to change the `duration` in `simulate`.

### Adding a motor

Now add a motor to the pendulum and zoom in on the point (π, 0).
We will discuss how to choose the motor torque *u* in a minute, but you can already play around with a visualisation similar to the one above.

```sh
uv run python pendulum.py manual
```

The sliders control the motor behaviour (details in the next section) and the initial angle of the pendulum.
The arrows show the resulting vector field (which takes into account the motor output!),
and the blue line shows the numerically integrated path of the system from the selected angle.

Did you notice that for some gains we can change the unstable fixed point (π, 0) into a stable one?
This should intuitively make sense:
if the motor reacts properly, it will keep the pendulum upright.
Now, let's dive into the details of how we can do it.

### Give the motor a rule

Suppose you release the pendulum from rest a little to the right of π.
What should the motor do while the pendulum is falling away?
How would the situation change if you gave it some initial angular velocity towards upright?

At a high level, there are two behaviours we would like.
First, we want to push against the lean, i.e., work against the pendulum falling down.
Second, we want to brake and stop close to the target point.

A simple way to do this is to make each response proportional to the error.
Our target angle is π and our target angular velocity is zero, so the two errors are Δθ = θ − π and Δω = ω − 0.
Each part gets a multiplier, called a gain (as in PID control):

$$u=-k_p\,\Delta\theta-k_v\,\Delta\omega.$$

The first term pushes against the lean and the second brakes the motion.

Now go back to the phase space visualisation and play around with the controls.
It should be a little clearer how the slider values affect the resulting plots.

### Math behind the phase space

Go back to the equation:

$$\ddot\theta=-\sin\theta-\delta\dot\theta+u.$$

Linearise the dynamics as in Lab 8, this time treating the motor torque *u* as an independent input.

$$x =
\begin{pmatrix}\theta \\ \dot\theta \end{pmatrix}$$

$$\dot x = f(\theta,\omega,u) =
\begin{pmatrix}\omega \\ -\sin\theta-\delta\omega+u\end{pmatrix}.$$

At upright and at rest, (θ, ω, u) = (π, 0, 0).
Calculate the three columns of the Jacobian there:

$$\left[\, A \mid B \,\right]
= \left.\left[\frac{\partial f}{\partial\theta}\quad
\frac{\partial f}{\partial\omega}\;\middle|\;
\frac{\partial f}{\partial u}\right]\right|_{(\pi,0,0)}.$$

The first two columns describe the response to a change in state, and the last describes the response to a change in torque.
Since the equilibrium torque is zero, Δu = u − 0 = u, so the local model is

$$\Delta\dot x \approx A\,\Delta x+B\,u,\qquad
\Delta x=(\theta-\pi,\omega)^T.$$

Collect your two slider gains in a row K = [kₚ, kᵥ] and substitute u = −K Δx.
Write the resulting dynamics in the form

$$\Delta\dot x \approx D\,\Delta x.$$

What is *D* in terms of *A*, *B*, and *K*?

### How should we choose the gains?

You may have found several pairs of gains that keep the pendulum upright.
Which pair would you use if you wanted to catch it quickly?
Would you make the same choice if your motor had to conserve effort (e.g., save battery)?

To make that choice, we need to say what we care about.
Imagine a meter ticking while the pendulum moves.
The more it leans or the faster it turns, the faster the meter ticks.
Applying torque also makes it tick.
We choose the weights *Q* for the state errors and *R* for the torque.
For example, doubling the torque makes its contribution four times as large.
Adding up these costs over time gives the total cost *J*:

$$J=\int_0^\infty \left(\Delta x^T Q\,\Delta x+u^T R\,u\right)dt.$$

A linear quadratic regulator (LQR) chooses the gains that minimise this cost for the linear model.
You supply the dynamics (*A*, *B*) and your weights (*Q*, *R*), and LQR gives you *K*.

Try the same pendulum with LQR choosing the gains.

```sh
uv run python pendulum.py lqr
```

Here *Q* = *qI*, so the *q* slider weights both the angle error and the angular velocity.
Start with q = r = 1 and keep the release angle fixed while you raise *q* to 10.
Are we closer to π after one second?
What price did we have to pay?

Return *q* to 1 and raise *r* from 1 to 10.
What do you observe?

Finally, take one screenshot with *r* = *q* = 1 and another with *r* = *q* = 10.
What can you say about the shape of the plots and the scale of the cost axes?

The starter obtains *A* and *B* by numerically differentiating the pendulum dynamics at upright.
Replace those matrices in `pendulum.py` with the ones you found on paper.
With the same weights, do you get the same gains and trajectory?

## Cartpole

Now we will tackle a different problem.
This time the motor pushes a cart with a pole attached to it.
Run [mujoco_cartpole.py](mujoco_cartpole.py) to see the MuJoCo model we will use.

<video width="640" height="480" controls>
  <source src="assets/mujoco-uncontrolled.mp4" type="video/mp4">
  Your browser does not support the video tag.
</video>

The goal is to get the cart to the centre and keep the pole upright, as in the pendulum case.

Open [mujoco_cartpole.xml](mujoco_cartpole.xml) and find the slider, the hinge, and the motor in the XML.
Which joint does a motor command act on directly?
Trace a command from `sim_step()` to the XML motor and use its `gear` and `ctrlrange` to work out the largest horizontal force it can apply.

The hinge reads θ = π when the pole stands upright, as in the pendulum exercise.
Which XML attribute sets that reference angle?
Find the four state errors (x, ẋ, θ − π, ω) in `one_run()`.
Which come from joint positions and which come from joint velocities?

### Balance the pole

Let φ = θ − π be the lean from upright, x the cart position, v the cart velocity, and ω the pole's angular velocity.
Write the state errors in the same order as in the Python code: z = (x, v, φ, ω)ᵀ.
The motor command *u* produces a horizontal force *F* = *G u*, where *G* is the motor's `gear[0]`.

Use the following cart-pole equations to derive *A* and *B* on paper:

$$\ddot\theta =
\frac{(M+m)g\sin\phi-\cos\phi\left(F+m\ell\omega^2\sin\phi\right)}
{(M+m)I_h/(m\ell)-m\ell\cos^2\phi}.$$

$$\ddot x =
\frac{F+m\ell\left(\omega^2\sin\phi-\ddot\theta\cos\phi\right)}{M+m}.$$

Here *M* is the cart mass, *m* is the pole mass, and ℓ is the distance from the hinge to the pole's centre of mass.
The equations use the pole's moment of inertia about the hinge, *Iₕ*.
MuJoCo gives you the inertia about the centre of mass.
The snippet below applies the parallel-axis theorem for you and gives the parameters to use in `linearize(model)`:

```python
pole = model.body("pole")
M, m = model.body("cart").mass[0], pole.mass[0]
ell = pole.ipos[2]
I_h = pole.inertia[1] + m * ell**2
g = -model.opt.gravity[2]
G = model.actuator("slide").gear[0]
```

1. Write the four state rates as ż = (v, ẍ, ω, θ̈)ᵀ.
2. Linearise the system at the centred upright equilibrium, where z = 0 and u = 0.
   Substitute *F* = *G u* before differentiating.
   Note that the cart acceleration depends on the angular acceleration.
   You can substitute the full expression before linearising, or linearise the angular acceleration first to keep the algebra shorter (since we discard higher-order terms anyway).
3. Collect the coefficients of the four state errors in *A* and the coefficients of *u* in *B*, so that ż ≈ Az + Bu.
   Implement your expressions in `linearize(model)` in `mujoco_cartpole.py`.
   **Check your signs:** starting exactly upright, which way do the cart and pole initially accelerate under a small positive command?
   Once you have derived *A* and *B* on paper, you can check your work in the optional [SymPy notebook](cartpole-jacobian.ipynb).
   It works through the pendulum first, then lets you compare the cart-pole matrices with your own `linearize(model)`.
   To open it from the lab directory, run `uv run --isolated --group notebook jupyter lab cartpole-jacobian.ipynb`.
4. Start with `Q = np.eye(4)` and `R = np.eye(1)`, then enable `K, _, _ = control.lqr(A, B, Q, R)` in `one_run()`.

Run the same script again.
Did you manage to balance the cartpole?

<video width="500" height="400" controls>
  <source src="assets/mujoco-controlled.mp4" type="video/mp4">
  Your browser does not support the video tag.
</video>

To see the cart catch a leaning pole, try adding `data.joint("hinge").qpos[0] += 0.05` just before `mujoco.mj_forward(model, data)` in `sim_reset()`.
Try the same release with different weights in *Q* and *R* and see if you can get the cart back to the centre faster.

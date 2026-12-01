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

We have a similar visualisation of a phase space in this lab,
but focused around the (π, 0) point.
We will discuss the details of motor control u design in a minute, but you can already play around with the visualisation.
The sliders control the motor behaviour (details in the next section) and the initial angle of the pendulum.
The arrows show the resulting vector field (which takes into account the motor output!),
and the blue line shows numerically integrated path of the system:
how the pendulum will behave given chosen motor behaviour, starting from the selected angle.

```sh
uv run python pendulum_views.py phase
```

Did you notice that for some gains we can change the unstable fixed point (π, 0) into a stable one?
This should intuitively make sense:
if the motor reacts properly, it will keep the pendulum upright.
Now, let's dive into the details on how exactly we can do it.

### Give the motor a rule

Suppose you release the pendulum from rest a little to the right of π.
What should the motor do while the pendulum is falling away?
How would the situation change if you gave it some initial angular velocity towards upright?

On a high level, there are two behaviours we would like.
First, we want to push against the lean, i.e., work against the pendulum falling down.
Second, we want to brake and stop close to the target point.

A simple way to do this is to make each response proportional to the error.
Our target angle is π and our target angular velocity is zero, so the two errors are Δθ = θ − π and Δω = ω − 0.
Each part gets a multiplier, called a gain (as in PID control):

$$u=-k_p\,\Delta\theta-k_v\,\Delta\omega.$$

The first term pushes against the lean and the second brakes the motion.

Now go back to the phase space visualisation and play around with the controls.
It should be a little bit more clear why you get the behaviour you do with different values on the sliders.

### Math behind the phase space

Go back to the equation:

$$\ddot\theta=-\sin\theta-\delta\dot\theta+u.$$

Linearise the dynamics as in Lab 8, this time treating the motor torque *u* as an independent input.
The state is x = (θ, ω)ᵀ, where ω = θ̇.

$$\dot x = f(\theta,\omega,u) =
\begin{pmatrix}\omega \\ -\sin\theta-\delta\omega+u\end{pmatrix}.$$

At upright and at rest, (θ, ω, u) = (π, 0, 0).
Calculate the three columns of the Jacobian there:

$$\left[\, A \mid B \,\right]
= \left.\left[\frac{\partial f}{\partial\theta}\quad
\frac{\partial f}{\partial\omega}\;\middle|\;
\frac{\partial f}{\partial u}\right]\right|_{(\pi,0,0)}.$$

The first two columns describe the response to a change in state, and the last describes the response to a change in torque.
Since the equilibrium torque is zero, Δu = u, so the local model is

$$\Delta\dot x \approx A\,\Delta x+B\,u,\qquad
\Delta x=(\theta-\pi,\omega)^T.$$

Collect your two slider gains in a row K = [kₚ, kᵥ] and substitute u = −K Δx.
Write the resulting dynamics in the form

$$\Delta\dot x \approx D\,\Delta x.$$

What is *D* in terms of *A*, *B*, and *K*?

### How should we choose the gains?

You may have found several pairs of gains that keep the pendulum upright.
Which pair would you use if you wanted to catch it quickly?
Would you make the same choice if your motor had to conserve effort?

To make that choice, we need to say what we care about.
Imagine a meter ticking while the pendulum moves.
The more it leans or the faster it turns, the faster the meter ticks.
Applying torque also makes it tick.
We choose the weights *Q* for the state errors and *R* for the torque.
For example, doubling the torque makes its contribution four times as large.
Adding up these costs over time gives the total cost *J*:

$$J=\int_0^\infty \left(\Delta x^T Q\,\Delta x+u^T R\,u\right)dt.$$

A linear quadratic regulator (LQR) chooses the gains that minimise this cost for the linear model.
You supply the dynamics (*A*, *B*) and your weights (*Q*, *R*).
The result you need for feedback is the gain row *K*.

Try it in `tiny_lqr.py`.
Run `uv run python tiny_lqr.py` once to see what happens with the motor off.
Then enter the matrices *A* and *B* you found above and keep the starting weights Q = I and R = [1].
Before the simulation loop, compute `K, S, E = control.lqr(A, B, Q, R)`.
Inside the loop, `state` already contains your two errors.
Use *K* and `state` to replace the zero torque with your motor rule.
Run the script again and compare the angle and motor command over the six seconds.

What if torque becomes ten times as expensive?
What if *both* the state errors and the torque become ten times as expensive?
Make a prediction, then open the cost visualisation.

```sh
uv run python pendulum_views.py cost
```

Compare **Baseline**, **10 × R**, and **10 × Q and R**.
Each run starts from the same angle and uses the gains calculated for those weights.
The upper plots show the angle and the torque.
The lower plots show how fast the meter ticks and the total cost so far.
Which two runs would look the same in a video?
How can their total costs differ?

## Balance a pole by pushing its cart

This time the motor pushes the cart underneath the pole.
Suppose the pole is leaning to the right.
Which way would you move the cart to catch it?

First watch what happens with the motor off.
The cart starts at the centre, the pole leans two degrees from upright, and both are at rest.

```sh
uv run python simple-cartpole.py --no-force
```

Now set `INITIAL_POLE_ANGLE = math.pi` and repeat with noise still off.
Why does this run look different?
Restore the two-degree lean for the controller test.
The simulation ends when the lean reaches 45 degrees or the run reaches its step limit.

<video width="512" height="208" controls>
  <source src="simple-free.mp4" type="video/mp4">
  Your browser does not support the video tag.
</video>

Open `CartPoleModel.step()` in `simple-cartpole.py`, our adaptation of the [Microsoft cart-pole example](https://github.com/microsoft/cartpole-py/blob/main/cartpole.py).
It applies one command for one timestep.
Read the new state with `state()`.

The angle convention is the same as before: upright is θ = π and the lean is Δθ = θ − π.
We now also want the cart to return to the centre, so we need its position *x* and velocity ẋ.
Use the four errors in the order (x, ẋ, Δθ, Δω).

The following equations give the angular acceleration of the pole and the horizontal acceleration of the cart.
Here *M* is the cart mass, *m* is the pole mass, and *l* is **half** the pole length.
With noise off, the horizontal force is *F* = `FORCE_MAG` × *u*.

$$\ddot{\theta} = \frac{(M+m)g\sin(\Delta\theta) - \cos(\Delta\theta)\left[F+ml\,\omega^2\sin(\Delta\theta)\right]}{l\left[\tfrac43(M+m)-m\cos^2(\Delta\theta)\right]}.$$

$$\ddot{x}=\frac{F+ml\left[\omega^2\sin(\Delta\theta)-\ddot{\theta}\cos(\Delta\theta)\right]}{M+m}.$$

1. Write down the four state rates and linearise at the centred upright equilibrium, as you did for the pendulum.
   Which two rows can you fill in before differentiating either acceleration?
   Return your matrices *A* and *B* from `linearize()`.
2. Check *B* before calculating the gains.
   Start at the exact equilibrium and apply a small positive command for one step with noise off.
   In which direction do the cart and pole start to move?
   Compare the measured change in state with the Euler prediction *hBu*, where *h* is `STEP_DURATION`.
3. Start with identity weights for *Q* and *R* and run `uv run python simple-cartpole.py` from the two-degree lean.
   Does the cart first move the way you predicted?
   Where does it end up?
4. Try starting the cart farther from the target with `INITIAL_CART_POSITION = -3`.
   Then set `INITIAL_POLE_ANGLE = math.pi` and finally add force noise with `FORCE_NOISE = 0.02`.
   Change one setting at a time.
   The cart command is limited to ±1.
   When it reaches that limit, can the motor still apply the command your linear controller asks for?

<video width="512" height="208" controls>
  <source src="simple-controlled.mp4" type="video/mp4">
  Your browser does not support the video tag.
</video>

The controlled clip illustrates the offset-start experiment.

## Will the same controller work in MuJoCo?

Imagine giving both carts the same small command while the poles stand upright.
Will the carts pick up the same speed?
Before reusing your gains, try to predict the result.

Open `mujoco_cartpole.xml` alongside `simple-cartpole.py`.
First follow the command from the controller to the motor.
In Python, look at `FORCE_MAG`.
In the XML, look at the motor’s `gear` and `ctrlrange`.
Does the same command produce the same force?

Next compare the poles.
Where is the mass relative to the hinge?
After loading the MuJoCo model, inspect `model.body_mass`, `model.body_ipos` (centre of mass), and `model.body_inertia`.
Which of those quantities would affect the pole’s response even if you matched the force?

Repeat your one-step experiment to check your prediction.

1. In MuJoCo, start with fresh `MjData` so the pole is upright and at rest.
   The hinge reads θ = π here too.
2. Set `data.actuator("slide").ctrl` to the same small command you tested in Python and call `mujoco.mj_step(model, data)` once.
   Read the velocities of the slider and hinge joints.
3. The simulators use different timesteps.
   Divide each change in velocity by its own timestep to compare the two accelerations.

Use what you measured to decide which parts of your linear model need to change.
If you also want to check a column of *A*, vary one state coordinate slightly with the motor off and measure how the state rates change per unit of that perturbation.
Complete the controller in `mujoco_lqr.py` using the same four state errors as before.
Run `uv run python mujoco_lqr.py`.
This time the starter pushes the cart for 50 steps before handing control to your feedback rule.
Where do the cart and pole settle?
Using your one-step measurements, explain whether balancing both poles required the two simulators to have identical dynamics.

<video width="500" height="400" controls>
  <source src="mujoco-controlled.mp4" type="video/mp4">
  Your browser does not support the video tag.
</video>

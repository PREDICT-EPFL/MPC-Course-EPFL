# A predictive safety filter for a reversing truck

ME-425 Model Predictive Control, project 2026.

## Introduction
Imagine that you are learning to drive a truck with a trailer.
Driving forward is easy: the trailer follows the truck and straightens itself after every turn.
Reversing is another matter.
To push the trailer to the left you must first steer to the right, and once the trailer starts turning it keeps turning unless you correct it.
Every small mistake grows.
The angle between the truck and the trailer, the hitch angle, drifts a little, then a lot, and if you correct it too late it passes the point where even full counter-steer cannot bring it back.
The trailer then folds into the truck.
Drivers call this a jackknife, and it is the end of the manoeuvre.

In this project you will not design a controller, *you will be* the controller.
What you will design is what we call a _safety filter_, an additional component that sits in between you and the system to make sure you do not jackknife or crash our truck.
You will be able to drive such a truck, in simulation, with a joystick, and try to park in reverse down a straight corridor.
As long as the control commands you choose are safe, the filter should let them through unchanged.
When keeping your steering would unavoidably lead to a jackknife or a crash into a wall, the filter will have to change it by as little as needed.
You can think of the safety filter as a driving instructor with a second steering wheel.
You, the student, drive, the instructor watches, and the instructor takes over only when needed, and then only as much as needed.

Such a safety filter treats the controller as a black box and does not assume anything about its underlying objectives or its behavior.
Here it is a human driver but it could also be a learned control policy or a mistuned controller: something that may perform well but gives no guarantee.
The filter lets the controller act freely and steps in only to keep some pre-defined safety constraints satisfied.
Researchers in model predictive control (MPC) introduced it a few years ago, and the concepts you learned in class, the prediction model, the constraints, the invariant terminal set and recursive feasibility, are enough to understand it.
It takes those concepts beyond the limited setting of the lectures to show you how the knowledge you acquired is useful for more than the regulation of linear time-invariant systems.

Throughout the project, you will be asked to build three versions of this filter, each fixing a limitation of the previous one, which you can see by driving yourself in simulation or using pre-defined control sequences that we provide.

## Logistics
The project is designed for groups of three.
Smaller groups are allowed at your own risk.

You will hand in your code and a PDF report, which are worth 20% of your final grade, by Friday 8 January 2027 at 23:59.
Details are in the section "Report and submission" at the end of this handout.

Your understanding of the project and the experiments you will do will also be tested in a question in the written exam worth an additional 20% of your grade.

Coding agents are allowed, but it is strongly recommended that you do the questions and interpret the experiments yourself, since you will be asked about them on the final exam.

Each part of the handout consists of *Todos* and *Deliverables*.
The *Todos* are experiments, reading and code that walk you through the part.
They are not graded, but the *Deliverables* and the exam questions build on them.
The *Deliverables* are what you have to submit in the report.

The section "Bonus: two trailers" is a graded bonus worth up to 2% of the final grade.
It can make up for points lost elsewhere in the project, but the project never counts for more than 20%.

## Background on safety filters

This section formalizes the concept of safety filter introduced above.
For those interested, we refer to this paper on predictive safety filters for nonlinear systems: [Wabersich and Zeilinger, 2021](https://arxiv.org/abs/1812.05506).
It goes further than our project, and you do not need to read it to complete the project.

### Safety filters in general
Let's take a general discrete-time system $x(t+1) = f(x(t),u(t))$ together with some state and control constraints $x(t) \in \mathcal{X}, u(t) \in\mathcal{U}$ that we want to enforce at every sampling time $t$.
Satisfaction of these constraints will be what we define as _safe_.

For a black-box controller producing an arbitrary sequence of _desired control inputs_ $u_D(t)$, the closed-loop system $x(t+1) = f(x(t), u_D(t))$ is not guaranteed to be safe.
The black-box controller may be non-deterministic, or it may not have been designed appropriately.
We therefore want to design a _safety filter_, i.e. a safety policy $\pi_S(x, u_D)$ such that the closed-loop system $x(t+1) = f(x(t), \pi_S(x(t), u_D(t)))$ remains safe independently of the values taken by $u_D(t)$.
This is summarized in the following system diagram.

![The safety filter between the driver and the truck](figures/filter.svg)

A trivial way to design such a safety policy would be for example to design a stabilizing controller that satisfies the constraints and completely ignores $u_D$, but it wouldn't really be a filter.
In the case of the truck, you could imagine a safety policy that always keeps a zero steering angle, completely ignoring your intention to turn.
It is technically safe to do nothing, but not useful in practice.
We instead want the safety policy to be _minimally invasive_, in the sense that if applying $u_D(t)$ doesn't compromise safety, that is what the safety policy will forward: $\pi_S(x(t), u_D(t)) = u_D(t)$.

While there are multiple approaches to design safety filters with these properties, all of them are model-based.
This is necessary because gauging the future safety requires understanding how the system will evolve, therefore it requires knowledge of its dynamics.
The approach we follow in this project is based on an MPC framework and is termed a _predictive safety filter_.

### Predictive safety filters
This specific family of safety filters is based on the following receding horizon optimal control problem:

$$
\begin{aligned}
\min_{x_0,u_0, \dots} \quad & J(u_D, x_0, u_0, \dots ) & (1) \\
\text{s.t.} \quad & x_0 = x(t), & (2) \\
& x_{k+1} = f(x_k, u_k), \quad \forall k\geq 0  & (3)   \\
& u_k \in \mathcal{U}, \quad \forall k\geq 0, \qquad x_k \in \mathcal{X}, \quad \forall k\geq 1 & (4) \\
\end{aligned}
$$

At a sampling instant $t$, it computes an infinite control sequence $u_k$ that when applied to the system (constraint (3)) starting in the current state (constraint (2)) satisfies the safety constraints at all times (constraint (4)).
These constraints (2-4) are the same kind of constraints you encounter in classical MPC problems.
The state constraints start at $k = 1$ because $x_0$ is the current state, which no input can change.

As long as the optimization problem above stays feasible, any feasible sequence $u_k$ is a good candidate to build a safety policy.
However, we usually don't want _any_ candidate, but at the very least one that gives us the minimally invasive property above.
For this, we can choose a cost like

$$ J(u_D, x_0, u_0, \dots) = \Vert u_0 - u_D\Vert^2 $$

If the desired control $u_D$ already satisfies the control constraints, the resulting $x_1$ satisfies the state constraints, and there exists a sequence $u_1,u_2,\dots$ that still keeps the system safe, then the optimal solution will be $u_0=u_D$ and the cost will be zero.
If the desired control $u_D$ is such that no future sequence $u_1,u_2,\dots$ can avoid violating the constraints, then the optimal $u_0$ will be the closest control that doesn't lead to violations.
You can think of this sequence $u_1, u_2,\dots$ as a _backup control sequence_ that is computed to be sure that we can always stay safe.

Note how this cost function differs from classical MPC: instead of designing it to shape the future state trajectory (e.g. to make it converge to a steady state or to follow a reference), we only care about this backup control sequence.

As written above, the predictive safety filter is intractable because it is an infinite dimensional optimization problem.
Much like in classical MPC, we can make it finite dimensional by instead only predicting a finite control sequence $u_0,u_1,\dots,u_{N-1}$ that will make the state land into a forward invariant set $\mathcal{X}_f$ for some terminal controller:

$$
\begin{aligned}
\min_{x_0,u_0, \dots, u_{N-1},x_N} \quad & J(u_D, x_0, u_0, \dots,x_{N-1},u_{N-1},x_N) & (5) \\
\text{s.t.} \quad & x_0 = x(t), & (6) \\
& x_{k+1} = f(x_k, u_k), \quad k=0,\dots,N-1  & (7)   \\
& u_k \in \mathcal{U}, \quad k=0,\dots,N-1, \qquad x_k \in \mathcal{X}, \quad k=1,\dots,N-1 & (8) \\
& x_N \in \mathcal{X}_f , & (9)
\end{aligned}
$$

Much like classical MPC, this ensures recursive feasibility and therefore constraint satisfaction at all times.
The design of $\mathcal{X}_f$ and the terminal controller follows the methodology discussed in the lectures.

### When the solver fails
In theory the problem above always has a solution once it has had one.
In practice a solve can still fail: the model is never perfect, and a numerical solver can stop without an answer.
The plan computed at the previous sampling time is then still useful.
Its first input $u_0$ has already been applied, and the rest, $u_1, \dots, u_{N-1}$, is exactly the backup control sequence: it was computed to keep the system safe from the state the system is in now.
A predictive safety filter therefore stores the last plan it computed and, when a solve fails, applies the next input of that plan, and so on until a solve succeeds again.
You will implement this in part 2.

## Setup
You need the course's `mpc2026` conda environment, set up as in the repository's [README](../README.md).
If you had already created the environment before, please update it as described there.
Then, you can install the `tsf` package we will be building in this project:

```bash
conda activate mpc2026
cd project                       # if starting from the repo root
pip install -e .
pytest tests/test_tools.py
```
The last line should show one passing unit test, which checks that all the dependencies are installed.
The first time you run `pytest` or one of the project's commands, the model is compiled, which can take about a minute.
This is normal, and later runs start much faster.

To interact with the simulated truck and visualize its behavior with and without safety filters, we are going to use [Foxglove](https://foxglove.dev), a general and flexible tool for robotics.
It lets you create complex layouts to visualize heterogeneous data, both live and from data files.
You can create a free account [on this web page](https://app.foxglove.dev/signup) and use it from any Chromium-based browser (Chrome, Brave, Edge, etc.).
You can also install the [desktop app](https://foxglove.dev/download) if you prefer.

Once you have set up your account, you can click on `Open connection` and confirm the default URL (`ws://localhost:8765`).
You should see at the top of the window the URL with a red status indicating no data is coming in.
To start receiving data, you can start the simulation server from a terminal with the `tsf_play` command that was installed in your conda environment:
```bash
conda activate mpc2026
tsf_play
```
Data should be coming in and the red status should disappear.
If the status stays red, open the connection again with the URL `ws://127.0.0.1:8765`: on some computers Foxglove does not find the simulation under the name `localhost`.
To visualize the data, click on the `layout` menu on the right side of the URL, and click `Import from file...`.
You can select the one provided in `foxglove/truck-safety-filter.json`.
Once loaded and selected, you should see the following layout:
![](figures/foxglove-without-extension.png)
To also be able to control the truck, open the `foxglove` directory in your system file explorer and drag and drop the `truck-controls.foxe` file onto the Foxglove window.
This adds the "Drive" panel, with a joystick to control the truck and buttons to switch between your safety filters.
![](figures/foxglove-with-extension.png)

### Foxglove layout
In the "Drive" panel, the joystick's x axis steers (the front wheels turn by 35° at full deflection) and its y axis sets the speed, up to 2 m/s: up is forward, down is reverse.
Releasing it stops the truck.
Below the joystick, "reset" puts the truck back at the start, and the four filter buttons switch the safety filter, with the active one filled.

In the 3D view, the truck and its trailer are drawn as two boxes, which we call the *bodies*, and the bar that joins the trailer to the truck is the *drawbar*.
The truck turns orange while the filter changes your steering, purple while it drives on the backup plan because the filter found no new plan, and yellow while it brakes because no plan is left.
Every body turns red on a crash, which is a corner of a body touching a wall, or the trailer folding too far against the truck.
Each body shows its black wheels and axle, as in the figures of part 1.
The drawbar and the disc at each hitch are coloured by that hitch angle, from green far from the jackknife angle to red at it; they stay grey until you compute the jackknife angle in part 1.
Two paths are drawn next to the truck:
- The grey path is your current steering held over the same distance.
- The green path is the rest of the filter's current plan, run through the model of the truck.
  The bright line is the trailer's axle, the faint one the truck's rear axle.
  This is where the truck goes if you keep asking for what the filter applies.
  It turns purple when it is the rest of an older plan, the backup.

The other panels plot:
- the hitch angle in blue, between $\pm\phi_J$ in red, where $\phi_J$ is the jackknife angle of part 1;
- the steering you ask for in grey and the steering applied in blue;
- the wall margin, which is the distance from the closest body corner to a wall;
- the filter's solve time.

The "Filter state" panel shows, over time, whether the filter had a new plan (`ok`, green), drove on the backup (`backup`, purple), had no plan left (`no safe plan`, yellow) or crashed (`crash`, red), in the colours of the 3D view.
To keep the plots readable on a small screen, their legends are hidden: hover over a plot to read the name and value of each curve, or show the legend with the list icon in the plot's header.

### Provided code
The provided code is laid out as follows:
```
tsf/          model.py        the model of the truck: kinematics, corners, linearization and its error, jackknife angle
              sets.py         invariant sets with mpt4py (the course toolbox), tightening
              filters.py      the three filters and their sets
              sim.py          closed loop: speed, re-planning grid, backup plan, crash detection
              viz.py          Foxglove: recording and live server
              game.py         the optional game (see GAME.md)
              scripts/        play.py (live), model_experiments.py (part 1), benchmark.py (parts 2 to 4),
                              make_submission.py
tests/        test_tools.py     unit test to check installation
              test_model.py     unit tests for part 1
              test_linear.py    unit tests for part 2
              test_tube.py      unit tests for part 3
              test_nonlinear.py unit tests for part 4
              test_bonus.py     unit test for the bonus
foxglove/     the layout and the Drive panel (see above)
report/       put report.pdf here
```

Every piece of code you have to write is marked `# TODO` in `tsf/`.
Until you write it, it raises a `NotImplementedError`.
The scripts skip a filter that is not written yet, so you can run the simulation and drive from the start.
Everything else is provided and yours to use, in particular `discrete_linear_model`, `linear_corners`, `lqr`, `max_invariant_set`, `max_robust_invariant_set`, `robust_constraints`, `robust_error_set`, `invariance_violation`, the simulator (except what it does when a solve fails, which you write in part 2) and the scripts.

The line `pip install -e .` installed four commands in your conda environment:
- `tsf_play` starts the simulation that you drive from Foxglove;
- `tsf_model_experiments` runs the experiments of part 1;
- `tsf_benchmark` runs the scripted drivers of parts 2 to 4;
- `tsf_make_submission` zips your code and your report at the end.

They work from any folder, but they write their plots to `plots/` and their recordings to `runs/` in the folder you run them from, so run them from the `project` folder.

### Working as a group
We recommend that each group shares its code in a private Git repository that keeps the history of the course repository.
If we have to publish fixes during the project, you can then get them with one command.
One member creates an empty private repository, for example on GitHub, and pushes a copy of the course repository to it:
```bash
git clone https://github.com/PREDICT-EPFL/MPC-Course-EPFL.git mpc-project
cd mpc-project
git remote rename origin course
git remote add origin <the URL of your private repository>
git push -u origin main
```
The other members clone the private repository and add the course repository as a second remote:
```bash
git clone <the URL of your private repository> mpc-project
cd mpc-project
git remote add course https://github.com/PREDICT-EPFL/MPC-Course-EPFL.git
```
Do not fork the course repository on GitHub: a fork of a public repository is public too, and it would show your solutions to every other group.

Keep using your `mpc2026` environment, and run `pip install -e .` in the `project` folder of the group's copy.
The commands and the tests of an environment run the code of the last folder in which you ran `pip install -e .`, so do not run it in another copy afterwards.
`tsf_make_submission` checks this and stops if your environment runs the code of another folder.

When we publish a fix, we will announce it, and you get it with
```bash
git pull --no-rebase course main
git push
```
The announcement will also say whether you need to update the environment or run `pip install -e .` again.
You may share your code in another way, but you will then have to apply our fixes by hand.

## Part 0: drive

**Todo 0.1.** Run `tsf_play`, connect Foxglove, and drive forward and back.
Then try to reverse 50 m along the corridor without crashing.
Watch the hitch angle plot while you do.
Your drive is also stored as an MCAP file, `runs/live.mcap`, which you can open in Foxglove to replay it.

**Todo 0.2.** Read `sim.py`: how the loop decides when to call the filter, what it keeps of a successful plan (`self.plan`, `self.backup`), and how it brakes (`self.hold`).
Read the top of `filters.py`.

## Part 1: the model

In part 0, driving forward was easy, but reversing 50 m without crashing probably took you a few attempts.
Before you build a filter that helps you, it is worth understanding why reversing is so hard, and for this you need a model of the truck.
This part gives you the model, shows from it why reversing is unstable, and finds the hitch angle past which no filter can help any more.
The model lives in `tsf/model.py`.

**The state.**
The state is $x = (p_y, \theta, \phi)$:
- $p_y$ is the lateral position of the trailer's axle, measured from the axis of the corridor;
- $\theta$ is the heading of the trailer, measured from the axis of the corridor;
- $\phi$ is the hitch angle: the heading of the truck minus the heading of the trailer, so that the heading of the truck is $\theta + \phi$.

**The control inputs.**
The driver chooses two things:
- the speed of the truck, and with it the driving direction $d$: $d = +1$ when driving forward and $d = -1$ when reversing;
- the steering angle $\delta$ of the front wheels, which is limited to $\lvert\delta\rvert \le \delta_{\max} = 35°$.
  Front wheels turned by this maximum are at *full lock*.

The model does not use $\delta$ itself.
Its input is $u = \tan\delta / L_0$, where $L_0$ is the truck's wheelbase.
The input $u$ represents a curvature (in 1/m), that of the path which the truck's rear axle follows, and it maps one-to-one to the steering angle $\delta$ (in rad).
Nothing is lost by using it, and the equations are simpler with $u$: it appears in them linearly, where $\delta$ would appear inside a tangent.
The steering limit becomes $\lvert u\rvert \le u_{\max} = \tan\delta_{\max} / L_0$, so full lock is $u = \pm u_{\max}$.
In the rest of the handout, "the steering" means the input $u$.

The input $u$ is the only thing the filter changes.
The speed stays with the driver, and the filter never touches it.
The direction $d$ is therefore not an input of the model but a known, fixed value: there is one filter for driving forward, with $d = +1$, and one for reversing, with $d = -1$.

The figure below shows these symbols on a top view of the truck and its trailer, drawn to scale.
The lengths $L_0$, $M$ and $L_1$ appear in the equations below.

![Top view of the truck and its trailer|809](figures/anatomy.svg)

**The model.**
We do not describe the motion against time but against the distance $s$ that the truck's rear axle has travelled, and we write $x'$ for the derivative of the state with respect to $s$, that is, its change per metre travelled.
The model is

$$
\begin{aligned}
p_y' &= d\thinspace(\cos\phi + Mu\sin\phi)\sin\theta, \\
\theta' &= d\thinspace\frac{\sin\phi - Mu\cos\phi}{L_1}, \\
\phi' &= d\thinspace u - \theta' .
\end{aligned}
$$

We write these three equations as $x' = f(x, u, d)$.

> **Note the last equation:** the heading of the truck, $\theta + \phi$, changes by exactly $d\thinspace u$ per metre, which is linear in the input.
> Part 3 builds on this.

**Why per metre and not per second?**
The speed does not appear in the equations: it only decides how fast the truck moves along its path, and the path itself depends on the steering alone.
This is what allows the filter to change the steering only and to leave the speed to the driver.
The filter plans the steering on a grid of distance, in steps of 0.25 m, and its plan is valid at any speed.
Slowing down never invalidates a plan, and a stopped truck stays where it is, so braking is always available as a last resort when the filter has no plan left.

In the section "Background on safety filters" and in the rest of the class we only considered models that describe the evolution "through time".
This model instead describes an evolution "through space".
It is continuous, in space instead of in time.
The filters use it in discrete form, one step of 0.25 m at a time: $x_{k+1}$ is the state 0.25 m of travel after $x_k$.
This discrete model plays the role of the $f$ of the background section.

**The position along the corridor.**
The trailer's axle also has a position $p_x$ along the corridor, which follows

$$
p_x' = d\thinspace(\cos\phi + Mu\sin\phi)\cos\theta .
$$

It is not part of the state $x$ because we do not need to put any constraint on it: the corridor is straight and has no end, so the truck is equally safe wherever it is along the corridor.
The filter can also predict $p_y$, $\theta$ and $\phi$ without knowing $p_x$, since they evolve in the same way at every position along the corridor.
You never need $p_x$ in a Todo or in a filter.
Only the simulator and the drawing need it, so the code carries $x_\text{full} = (p_x, p_y, \theta, \phi)$, called `xfull`, and takes the state $x$ out of it as `xfull[1:]`.

**The default truck.**
The default `Truck` (the figure above is to scale) is 8.4 m long with a wheelbase of $L_0 = 5.5$ m and the hitch $M = 1.5$ m behind its rear axle.
It tows a 6 m trailer box centred on its axle, which is $L_1 = 4.5$ m behind the hitch.
Both bodies are 2.5 m wide.
The corridor is 12 m wide, and the truck crashes when a corner of one of the two bodies touches a wall.
The hitch articulates up to 60°, and reaching that angle is the jackknife crash.
The function `advance` follows the equations above numerically over a given distance.

**Todo 1.1.** Why is reversing so much harder than driving forward?
Find out from the equations, in five steps.
1. Linearize the three equations of the model around straight driving, $x = 0$ and $u = 0$: $A_c$ and $B_c$ are the Jacobians of $f$ with respect to $x$ and to $u$ at this point.
   Write the result as $x' = A_c x + B_c u$, with a 3 × 3 matrix $A_c$ and a 3 × 1 matrix $B_c$ that contain $d$, $L_1$ and $M$.
2. Compute the three eigenvalues of $A_c$.
   > _Hint_: $A_c$ is upper triangular, so its eigenvalues are the entries on its diagonal.
3. Say what each eigenvalue means.
   Look at each row of your linear model with $u = 0$: which state does the eigenvalue belong to, and does that state stay constant, integrate another state, decay or grow?
4. Set $u = 0$ in the row of $\phi$.
   This is a differential equation in $\phi$ alone.
   Solve it from an initial angle $\phi(0) = \phi_0$.
   Read off its rate per metre when driving forward and when reversing, as formulas and as numbers for the default truck.
   > _Hint_: the solution of the differential equation is an exponential in $s$.
5. Run `tsf_model_experiments growth`.
   It simulates the full model, not the linearized one, starting with the hitch at 1° and the steering straight, over 10 m forward and over 10 m in reverse.
   It plots the hitch angle against the distance on a logarithmic scale (`plots/model_growth.pdf`), where an exponential is a straight line.
   It also prints a table in the terminal with the slope of each line, which is the measured rate per metre.
   Compare the measured rates with those of step 4.

**Deliverable 1.1.** Write down:
1. Your matrices $A_c$ and $B_c$.
2. The three eigenvalues of $A_c$, each with one sentence that says which state it belongs to and what it means for the motion of the truck.
3. Your solution $\phi(s)$ and the two rates it predicts, next to the two measured rates of the table, with the plot.
4. In two or three sentences: why is reversing unstable while driving forward is not, and what does this mean for a human driver?

**Todo 1.2.** Past which hitch angle is the trailer lost?
1. Run `tsf_model_experiments equilibria`.
   It drives 120 m forward with 21 constant steering angles, from straight ($\delta = 0$) to full lock ($\delta = 35°$), and plots the hitch angle at the end of each run (`plots/model_equilibria.pdf`).
   With a constant steering, the hitch angle settles at a constant value: a steady state.
   The command also prints a table in the terminal, with the hitch angle that the trailer settles at under full lock and the largest $\lvert\phi'\rvert$ left at the end of the runs, which shows that the angle has settled.
2. Now find the same steady states from the model.
   Take the equation for $\phi'$, replace $\theta'$ by its expression, and set $\phi'$ to zero: for a constant steering $u$, the hitch angle settles at a constant value $\phi$.
   Solve for $u$ as a function of $\phi$.
   This is the steady-state relationship between $\phi$ and $u$.
3. Since $\phi'$ only changes sign with $d$, the same relationship holds forward and in reverse.
   The steady state is stable in one direction and unstable in the other.
   Which is which?
4. The **jackknife angle** $\phi_J$ is the steady-state hitch angle at full lock, $u = u_{\max}$.
   When reversing beyond it, even full counter-steer cannot reduce $\phi$, which grows until the hitch reaches its 60° limit.
5. Write `jackknife_angle` in `model.py`.
   With $u = u_{\max}$, your steady-state relationship is one equation in the one unknown $\phi_J$ that you can solve numerically.
   In the code, $L_1$ is `p.trailers[0].L`, $M$ is `p.M` and $u_{\max}$ is `p.u_max`.
   To verify your implementation, run `pytest tests/test_model.py` and make sure all its tests pass.
   > _Hint_: `scipy.optimize.brentq`, which is imported for you, finds the root of a function of one variable between two bounds.
   > Here you can use 0 and $\pi/2$.

The figure below shows the two angles, to scale.
On the left the hitch is at the jackknife angle and the front wheels are at full lock: this is a steady state, and reversing with any other steering makes $\phi$ grow.
On the right the hitch is at its 60° limit, the jackknife crash.

![The truck at the jackknife angle and at the hitch limit](figures/jackknife.svg)

**Deliverable 1.2.** Write down:
1. Your derivation of the steady-state relationship between $\phi$ and $u$.
2. The equation that defines the jackknife angle and the value your `jackknife_angle` returns for the default truck, next to the hitch angle at full lock of the table, with the plot.
3. In which direction the steady state is stable and in which it is unstable, and why.
   > _Hint_: what is the sign of $\phi'$ when $\phi$ is slightly larger than its steady-state value?
4. Why no filter can bring back a hitch angle beyond the jackknife angle while reversing, and what the driver must do instead.

**Todo 1.3.** Run `tsf_play` again.
The drawbar and the disc at the hitch are no longer grey: they go from green to red as the hitch angle approaches the jackknife angle that you just computed.
Reverse along the corridor and try to keep them green.
Then let them turn red once, and see what it takes to get out.

## Part 2: the linear filter

At the end of part 1, you kept the hitch angle away from the jackknife angle by hand.
In this part, you will build a first filter that does it for you, and that also keeps the truck away from the walls.
This filter uses the tools of the course exactly as you learned them: a linear model, the linear quadratic regulator (LQR) as the terminal controller, the maximal invariant set as the terminal set, and the MPC quadratic program (QP).
It is the simplest of the three filters.
Its weakness is the model: the truck is only linear near straight driving, and the end of this part is about what the approximation costs.

### How the linear filter works

We will implement the predictive safety filter of the background section, problem (5) to (9), for the truck.
For this we need to choose each of its ingredients: the model, the constraints, the terminal set and the cost.
The state is the $x = (p_y, \theta, \phi)$ of part 1 and the input is its $u$.

**The model.**
The filter needs a model that goes from one step to the next, and the linear filter needs it to be linear.
We get it from the model of part 1 in two stages:
1. We linearize it around straight driving, which gives the $x' = A_c x + B_c u$ that you computed in Todo 1.1.
2. We discretize this linear model over steps of 0.25 m.
   For a linear model with an input held constant over the step, the state at the end of the step can be computed exactly, so this stage adds no approximation.

The result is

$$
x_{k+1} = Ax_k + Bu_k ,
$$

where $x_k$ is the state after $k$ steps of 0.25 m and $u_k$ is the steering during step $k$, which is held constant over the step.
We provide a function that does both stages and returns $A$ and $B$, so you do not need to know how the second stage is done.

**The constraints.**
The filter has to enforce three things.
1. The steering stays within its limit: $\lvert u_k \rvert \le u_{\max}$.
2. The truck and the trailer stay inside the corridor.
   Both are rectangles, so they are inside the corridor when their eight corners are.
   The lateral position of a corner is a nonlinear function of $x$, so we linearize it too: the lateral positions of the eight corners are approximately $Cx + c_0$, with a matrix $C$ and a vector $c_0$ that have one row per corner.
   We provide a function that returns $C$ and $c_0$.
   The corridor has the width $w = 12$ m, and we keep a margin of $m = 0.1$ m to each wall.
3. The angles stay small.
   From part 1, the bound we would like on the hitch angle is the jackknife angle that you computed there: up to it, the trailer can still be brought back.
   The linear model does not allow this: it is only accurate near straight driving, and its error grows with the angles.
   We therefore have to be more conservative, and we bound both $\theta$ and $\phi$ by 30°.
   Parts 3 and 4 come back to this limitation.

The last two together are the state constraints

$$
\mathcal{X} = \lbrace x : \lvert Cx + c_0 \rvert \le \tfrac{w}{2} - m, \quad
\lvert\theta\rvert \le 30°, \quad \lvert\phi\rvert \le 30° \rbrace .
$$

**The terminal set.**
As in the lectures, we need a terminal controller and a set that is invariant under it.
The terminal controller is the LQR $u = Kx$ of the linear model, with weights $Q$ and $R$.
The terminal set $`\mathcal{X}_f`$ is the maximal invariant set of $x_{k+1} = (A + BK)x_k$ inside $\mathcal{X} \cap \lbrace x : \lvert Kx \rvert \le u_{\max} \rbrace$.
The steering limit must be part of this set, because the terminal controller has to respect it too.
You computed such sets in the programming exercises, and we provide the function that does it.

**The optimization problem.**
Every 0.25 m of travel, the filter solves the following QP over a horizon of $N$ steps:

$$
\begin{aligned}
\min_{u_0, \dots, u_{N-1}} \quad
& (u_0 - u_D)^2 + \varepsilon \sum_{k=0}^{N-1} u_k^2 \\
\text{s.t.} \quad
& x_0 = x(t), \quad x_{k+1} = Ax_k + Bu_k, \quad \lvert u_k\rvert \le u_{\max}, \\
& x_k \in \mathcal{X} \quad (k = 1, \dots, N-1), \quad x_N \in \mathcal{X}_f .
\end{aligned}
$$

Here $x(t)$ is the state measured at the current grid point and $u_D$ is the steering that the driver asks for.
The filter applies the first input $u_0$ of the solution, and we call the whole solution $u_0, \dots, u_{N-1}$ the *plan*.
The first term of the cost is the one of the background section.
The second term, with the small weight $\varepsilon = 10^{-3}$, makes the plan unique.
Without it, many plans would have the same cost, and the plan drawn in green in Foxglove would jump from one to another.

**The closed loop.**
The simulator solves the QP each time the truck has travelled another 0.25 m.
When the solve succeeds, it applies $u_0$ and stores the rest of the plan, $u_1, \dots, u_{N-1}$, as the backup of the section "When the solver fails".
What it does when the solve fails is for you to write.
Note that the constraints are only imposed every 0.25 m, so between two such points a corner can come slightly closer to the wall than the margin.

**The two directions.**
The model depends on the driving direction, so the provided code builds one filter for driving forward and one for reversing, and the simulator picks one from the sign of the speed.

### What you have to do

The code of Todo 2.4 is in `tsf/sim.py`, and that of the other Todos in `tsf/filters.py`.
In both files, each place where you have to write code is marked `# TODO`.

**Todo 2.1.** Choose a first tuning, in the function `default_tuning`.
Three choices are left to you in this filter: the horizon $N$ and the weights $Q$ and $R$ of the LQR.
Everything else is fixed.
The function `default_tuning` returns a `Tuning`, which is a small record with four fields: the horizon `N`, the matrices `Q` and `R`, and `angle_lim`, which only parts 3 and 4 use.
The filters, the commands and the tests all get their tuning from this function.
1. When `kind` is `"linear"`, return a `Tuning` with $N = 20$ and identity matrices for `Q` and `R`.
   `R` is a 1 × 1 matrix, `np.eye(1)`.
   These values are only a start, and you will tune them in Todo 2.5.
2. For the other values of `kind`, raise a `NotImplementedError`.
   The commands then skip the filters that you have not written yet.

**Todo 2.2.** Build the sets, in the function `linear_setup`.
The function already computes $A$ and $B$ with `discrete_linear_model`, $C$ and $c_0$ with `linear_corners`, and the gain $K$ with `lqr`.
You add the two sets.
1. Build $\mathcal{X}$.
   Write its definition above as rows $Hx \le h$: two rows per corner, one for each wall, and two rows per angle.
   Then `Polyhedron.from_Hrep(H, h)` builds the set, as in the exercises.
   In the code, the 30° bound on the angles is the constant `LIN_LIM`, defined at the top of the file, and the limit $u_{\max}$ is `p.u_max`.
2. Build $`\mathcal{X}_f`$.
   Add the two rows $\pm Kx \le u_{\max}$ to $\mathcal{X}$, and call `max_invariant_set`, which is in `tsf/sets.py`, with the matrix $A + BK$ first and the resulting set second.
3. Return `LinearSetup(A, B, K, X, Xf)`.

The steering limit $\lvert u \rvert \le u_{\max}$ is not a set of `LinearSetup`: you write it directly in the QP of Todo 2.3.

To check your sets, run `pytest tests/test_linear.py -k terminal_set`.
It checks, with one linear program per facet, that your $`\mathcal{X}_f`$ is invariant under $x_{k+1} = (A + BK)x_k$ in both directions; the tests are in `tests/test_linear.py` if you want to see exactly what they check.

**Todo 2.3.** Write the QP, in `LinearFilter.__init__`, with CVXPY, as in the programming exercises.
The variables and the parameters are declared for you:
- `X` holds the states, with $x_k$ in row `X[k]`, and `U` holds the inputs, with $u_k$ in row `U[k]`;
- `x0` is the measured state $x(t)$ and `u_D` is the steering the driver asks for.

The model and the sets of Todo 2.2 are in `lin`, and $u_{\max}$ is `km`.
A set `P` of mpt4py holds its rows in `P.A` and `P.b`.
Write the list `constraints` and the expression `cost` of the problem above.
In the code, $\varepsilon$ is the constant `EPS`.
The problem is built once here, and the method `solve`, which is provided, only sets the two parameters and calls PIQP, a QP solver developed in our lab.

Before you go on, check your QP on a few states.
Build the reverse filter with `flt = LinearFilter(Truck(), 12.0, -1)` and call `plan = flt.solve(xfull, u_D)` from, for example, `xfull` $= (0, 0, 0, 20°)$, with the angle in radians, and $(0, 3, 0, 0)$, with $u_D = 0$ and $u_D = \pm u_{\max}$.
Run the plan `plan.u` through $x_{k+1} = Ax_k + Bu_k$, with `flt.lin.A` and `flt.lin.B`, and plot $\theta_k$, $\phi_k$ and the corner positions $Cx_k + c_0$, from `linear_corners`, against $k$, together with their bounds.
The predicted states should stay inside $\mathcal{X}$, and $u_0$ should be very close to $u_D$ when the driver's request is safe: the small $\varepsilon$ term pulls it slightly towards zero.

**Todo 2.4.** Decide what happens when a solve fails, at the end of the method `_replan` in `tsf/sim.py`, as described in the section "When the solver fails".
1. When a solve fails and the list `self.backup` is not empty, take its first input out with `self.backup.pop(0)`, store it in `self.u`, which is the steering the simulator applies, and set `self.status = f"backup ({plan.status})"`.
2. When the list is empty, brake: set `self.hold = True`, which makes the simulator brake, and `self.status = f"no safe plan ({plan.status})"`.
   The truck then moves again only when a solve succeeds.
   Write the two status strings exactly as given: Foxglove and the benchmark read them.
3. Run `pytest tests/test_linear.py`: all its tests should pass.
   Besides the terminal set, they check, among other things, that a scripted failed solve makes the simulator drive on the backup and then brake, and that the linear filter keeps the `constant` driver safe.
4. Run `tsf_play --filter linear` and reverse.
   Try to crash: weave, hold full lock, aim at a wall.
   Watch when the truck turns orange, purple or yellow and what the "Filter state" panel shows.
   Switch the filter off and on with the buttons.
5. Run the benchmark, `tsf_benchmark --filters off linear`.
   This command compares filters on the same manoeuvres.
   It runs three scripted drivers, which reverse 80 m at 1.5 m/s:
   - `constant` holds a steering angle of 0.2 rad;
   - `weaving` asks for a steering angle of 20° times a sine with a 15 m period;
   - `switching` holds full lock and changes side every 10 m.

   Each driver runs once with every filter named after `--filters`, where `off` means no filter.
   The command prints a table in the terminal, with one row per driver and filter:
   - the outcome, the distance covered and the distance driven on the backup plan;
   - the number of failed solves, and the distance of the first failed solve with the hitch angle at this distance;
   - the mean and the largest change the filter made to the steering, as fractions of $u_{\max}$;
   - the largest hitch angle and the smallest distance to a wall;
   - the median and the largest solve time, which depend on your computer.

   It writes the plots `plots/benchmark_{driver}_states.pdf`, which show the hitch angle and the steering against the distance travelled.
   It also stores every run as an MCAP file, `runs/benchmark_{driver}_{filter}.mcap`, which you can open in Foxglove to replay it.

**Todo 2.5.** Tune the linear filter.
A filter should let the driver go as far as is safe.
We therefore measure a tuning by the size of its feasible set, which is the set of states from which the filter finds a plan, and we measure this size along the hitch angle:
1. Put the trailer on the axis of the corridor and aligned with it, $p_y = \theta = 0$, with the hitch at an angle $\phi$.
2. Call the method `solve` of the reverse filter with `xfull` $= (0, 0, 0, \phi)$ and a driver who steers straight, $u_D = 0$.
   It returns a plan whose field `ok` says whether the solve succeeded.
3. The largest $\phi$ for which `ok` is true is the *accepted hitch angle*.
   Find it by bisection.

> _Hint_: to try another tuning without editing `default_tuning`, pass it to the filter of Todo 2.3 as `tuning`: after `import dataclasses`, `LinearFilter(p, 12.0, -1, tuning=dataclasses.replace(default_tuning("linear", p), N=40))` uses a horizon of 40 steps.

> _Hint_: call the filter's method `reset` before each solve.
> It changes nothing for the linear filter, but the nonlinear filter of part 4 otherwise starts each solve from the previous one's plan.

Plot the accepted hitch angle against $N$ for two weightings: the identity weights of Todo 2.1, and $Q = \mathrm{diag}(1, 100, 100)$ with $R = 1$, which weighs the angles 100 times more.
Ask yourselves:
- How does the accepted angle change with $N$, and why?
- Can it exceed the 30° bound on the angles, and why?
- Do $Q$ and $R$ change it?
  What do they change in the terminal set?

Then put your tuning in `default_tuning`.
It must meet the following specs:
- an accepted hitch angle of at least 30°;
- no crash with the three drivers of `tsf_benchmark`.

**Todo 2.6.** Run `tsf_play --filter linear` with your tuning and reverse the 50 m of part 0 again.
Drive as carelessly as you like, and watch what the filter lets through and what it corrects.

**Deliverable 2.1.** Your design of the linear filter:
1. The sets $\mathcal{X}$ and $\mathcal{X}_f$ in reverse, for the two weightings of Todo 2.5: their projections on the $(\theta, \phi)$ and $(p_y, \phi)$ planes, with $\mathcal{X}_f$ drawn over $\mathcal{X}$, and an explanation of the difference between the two weightings.
   > _Hint_: with mpt4py, `Xf.projection(dims=(1, 2)).plot(ax)` plots the first projection of $\mathcal{X}_f$.
2. Your tuning ($N$, $Q$ and $R$), with the plots of Todo 2.5 and the answers to its three questions.
3. The numbers that show that your tuning meets the two specs.

**Deliverable 2.2.** The linear filter in closed loop, in the benchmark with your tuning of Todo 2.5, whose rows also appear in the table of Deliverable 4.2:
1. The lectures prove that the shifted plan stays feasible, yet the linear filter fails to solve.
   For each driver whose run has a failed solve, give the distance of the first failed solve and the hitch angle at this distance, both printed by the benchmark, and the distance driven on the backup plan.
   Explain how the solves can fail.
2. What the truck does while it drives on the backup plan, and why it brakes when the backup runs out.

## Part 3: the tube filter

At the end of part 2, the linear filter sometimes had no new plan, and the truck drove on its backup plan or braked.
Recursive feasibility promises that a filter never runs out of plans, but it assumes that the model used for the predictions is exact, and the linear model is only an approximation of the truck.
The lectures have a tool for a model that is wrong by a bounded amount: tube MPC.
In this part, you will build a filter with it, and compare it with the linear filter.

### How the tube filter works

We keep the linear model of part 2, and we now also account for its error.
The idea is the one of the lectures: we treat the error of the model as a bounded disturbance, plan with the linear model, and keep the true state inside a tube around the planned one.

**The linearization error.**
The linear model is only wrong by what the linearization neglects.
Over one step of 0.25 m, the true state, which follows the equations of part 1, becomes

$$
x_{k+1} = Ax_k + Bu_k + w_k ,
$$

where $w_k$ is the *linearization error*: the true next state minus the one that the linear model predicts.
This error depends on the angles and on the steering, and it grows with them.
It is bounded as long as the angles stay within a limit that we choose and the steering stays within $u_{\max}$.
We call this limit `angle_lim`, as in the code, and it is a new choice of the tuning.

We do not derive a bound on the error by hand.
We measure it: we compute the error at many values of $\theta$, $\phi$ and $u$ between their limits, and keep the largest error found for each of the three components of the state, $\bar w = (\bar w_{p_y}, \bar w_\theta, \bar w_\phi)$.
We measure in the same way how far the true lateral position of each corner can be from its linear approximation $Cx + c_0$.
A bound measured at sample points is not a proven bound, and we accept this here.

**The disturbance set.**
Recall from part 1 that the heading of the truck, $\theta + \phi$, changes by exactly $d\thinspace u$ per metre.
Over a step of 0.25 m with a constant $u$, it therefore changes by exactly $0.25\thinspace d\thinspace u$, both in the true model and in the linear one.
The linear model makes no error on $\theta + \phi$, so the errors on $\theta$ and on $\phi$ always sum to zero: $w_\theta + w_\phi = 0$.
The set of all the errors we have to expect is

$$
\mathcal{W} = \left\lbrace w = (w_{p_y}, w_\theta, w_\phi) : \lvert w \rvert \le \bar w, \quad w_\theta + w_\phi = 0 \right\rbrace ,
$$

where the inequality holds for each component.
This set is flat: it lies in a plane.

**The state constraints.**
The set $\mathcal{X}$ is the one of part 2 with two changes.
1. The angles are bounded by `angle_lim` instead of 30°, because the error bound only holds within this limit.
2. The walls are moved inwards, for each corner separately.
   The true lateral position of corner $i$ is $C_i x + c_{0,i} + r_i$, where $C_i x + c_{0,i}$ is its linear approximation and $r_i$ is the error of this approximation.
   This is an error on the output of the model, the corner positions, and not on its state: it does not carry over from one step to the next, so it is not handled by the tube below.
   It does not depend on $p_y$, which moves the true and the linear corner alike, and within the angle limit it lies between the smallest and the largest error measured for this corner, $\underline{r}_i \le r_i \le \bar r_i$ (`r_lo` and `r_hi` in the code).
   The constraints on corner $i$ become

   ```math
   -\left(\tfrac{w}{2} - m\right) - \underline{r}_i \;\le\; C_i x + c_{0,i} \;\le\; \tfrac{w}{2} - m - \bar r_i ,
   ```

   so each wall moves inwards by how far the true corner can lie beyond its linear position, towards that wall.
   A state whose linear corner positions satisfy these constraints then has its true corners inside the corridor, with the margin $m$.
   This is not the tightening of tube MPC: it makes $\mathcal{X}$ a set of true states that are safe, and the tube tightens $\mathcal{X}$ further below.

You will write the measurement of the errors, and we provide the function that builds $A$, $B$, this $\mathcal{X}$ and $\mathcal{W}$ from it.

**The tube.**
With $w_k$ treated as a disturbance in $\mathcal{W}$, we are in the setting of the tube MPC lectures, and we use their notation:
- $x$ is the true state and $u$ is the steering that is applied;
- $z$ is the nominal state and $v$ is the nominal input, which follow the linear model without error, $z_{k+1} = Az_k + Bv_k$.

The steering that is applied follows the ancillary law $u = v + K_e(x - z)$, where $K_e$ is the LQR gain of the linear model with the weights $Q$ and $R$ of the tube filter's tuning.
The difference $e = x - z$ between the true state and the nominal one then follows $e_{k+1} = (A + BK_e)e_k + w_k$.
The gain $K_e$ decides how fast this difference is corrected, and you will tune its weights for a small tube.
We need a set $\mathcal{E}$ that this difference never leaves once it is inside, whatever the errors $w_k \in \mathcal{W}$: a robust invariant set.

**The set $\mathcal{E}$.**
In the lectures and in the programming exercises, $\mathcal{E}$ is the minimal robust invariant set, the Minkowski sum $\mathcal{W} \oplus A_e\mathcal{W} \oplus A_e^2\mathcal{W} \oplus \cdots$ with $A_e = A + BK_e$.
Here this set is too complex to compute: with three states and a flat $\mathcal{W}$, the sum has far too many vertices.
We therefore provide the function `robust_error_set(A_e, W, D)`, in `tsf/sets.py`, which returns an approximation of it: a robust invariant set that contains the minimal one and exceeds it by at most 10% in each direction given by a row of the matrix `D`.
The directions that matter are those in which the constraints are tightened below: the rows of $\mathcal{X}$, and $\pm K_e$.
The aside at the end of this part explains how the function works, but you do not need it.

**The tightened constraints.**
The filter plans the nominal state, and the true state can be anywhere in $z \oplus \mathcal{E}$.
As in the lectures, the nominal state and input therefore get tighter constraints:
- The state constraints become $\tilde{\mathcal{X}} = \mathcal{X} \ominus \mathcal{E}$.
  This Pontryagin difference needs no vertices: each row $a^\top x \le b$ of $\mathcal{X}$ becomes $a^\top x \le b - h_\mathcal{E}(a)$, where $h_\mathcal{E}(a) = \max_{e \in \mathcal{E}} a^\top e$ says how far $\mathcal{E}$ reaches in the direction $a$, and is one linear program.
- The steering limit becomes $\tilde u = u_{\max} - \max_{e \in \mathcal{E}} \lvert K_e e \rvert$.

When $\mathcal{E}$ is too large, nothing is left: $\tilde{\mathcal{X}}$ is empty or $\tilde u$ is not positive, and there is no tube filter for this tuning.

**The terminal set.**
The terminal set $`\tilde{\mathcal{X}}_f`$ is built as in part 2, from the tightened constraints and with the terminal law $v = Kz$ of part 2, whose gain $K$ comes from your tuning of the linear filter: it is the maximal invariant set of $z_{k+1} = (A + BK)z_k$ inside $\tilde{\mathcal{X}} \cap \lbrace z : \lvert Kz\rvert \le \tilde u\rbrace$.
The two gains do different jobs and are tuned for different goals: $K$ for a large terminal set, $K_e$ for a small tube.

**The optimization problem.**
Every 0.25 m of travel, the filter solves the following QP.
As in the lectures, the nominal initial state $z_0$ is a decision variable:

$$
\begin{aligned}
\min_{z_0, v_0, \dots, v_{N-1}} \quad
& \big(v_0 + K_e(x(t) - z_0) - u_D\big)^2 + \varepsilon \sum_{k=0}^{N-1} v_k^2 \\
\text{s.t.} \quad
& x(t) - z_0 \in \mathcal{E}, \quad z_{k+1} = Az_k + Bv_k, \quad \lvert v_k \rvert \le \tilde u, \\
& z_k \in \tilde{\mathcal{X}} \quad (k = 0, \dots, N-1), \quad z_N \in \tilde{\mathcal{X}}_f .
\end{aligned}
$$

The filter applies the steering $u = v_0 + K_e(x(t) - z_0)$, and the first term of the cost keeps this steering, not $v_0$, close to $u_D$.

**The closed loop.**
The simulator stores a plan of steering inputs as the backup, and the solution of this QP is a plan of nominal inputs $v_k$.
The filter therefore turns its solution into a plan of steering inputs: it follows the equations of part 1 over the horizon and applies $u = v_k + K_e(x - z_k)$ at each step.
This is provided.

### What you have to do

The code of Todo 3.1 is in `tsf/model.py`, and that of Todos 3.2 and 3.3 in `tsf/sets.py` and `tsf/filters.py`.

**Todo 3.1.** Measure the linearization error, in the function `linearization_error` in `tsf/model.py`.
The function receives the truck `p`, the direction `d`, the step length `ds`, the limit `angle_lim` and a number `n` of points per axis, and it already computes $A$, $B$, $C$ and $c_0$.
1. Build a grid of states and inputs: `n` values of each angle between `-angle_lim` and `angle_lim`, `n` values of $u$ between $-u_{\max}$ and $u_{\max}$, and all their combinations.
   Keep $p_y = 0$: the lateral position enters the true model and the linear model in the same way, so it does not change the error.
2. For every point of the grid, compute the state after one true step of length `ds` with `advance`, and subtract the prediction $Ax + Bu$ of the linear model.
   The largest absolute value of each component over the grid is $\bar w$.
3. For every point of the grid, compute the true lateral positions of the corners with `corners`, and subtract $Cx + c_0$.
   Keep the smallest and the largest value of each corner over the grid.
4. Return the three arrays: $\bar w$, the smallest corner errors and the largest corner errors.

> _Hint_: `np.meshgrid` builds the grid.
> Both `advance` and `corners` work on `xfull`, so put a zero in front of each state for $p_x$.
> They accept all the points of the grid at once, with one `xfull` per column and one $u$ each: the call is `advance(xfull, u, d, ds, p)`, and `corners(xfull, p)[:, 1]` then holds the lateral positions of the corners.
> With one point per column, $Bu$ is `B @ u[None]` and $c_0$ is added as `c0[:, None]`.

**Todo 3.2.** Build the sets, in three steps.
1. Choose a first tuning, in `default_tuning` in `tsf/filters.py`.
   When `kind` is `"tube"`, return a `Tuning` with $N = 40$, identity matrices for `Q` and `R`, and `angle_lim` at 15°, in radians.
   In this tuning, `Q` and `R` are the weights of the ancillary gain $K_e$: the terminal gain $K$ keeps the weights of your linear tuning.
   You will tune these values in Todo 3.4.
2. Write `tighten(P, S)`, in `tsf/sets.py`.
   It returns the Pontryagin difference $P \ominus S$ of two polytopes: each row $a^\top x \le b$ of $P$ becomes $a^\top x \le b - h_S(a)$.
   The function `lp_max(c, G, g)` of the same file solves the linear program $\max_x c^\top x$ subject to $Gx \le g$, so `lp_max(a, S.A, S.b)` is $h_S(a)$.
3. Write the rest of `tube_setup`, in `tsf/filters.py`.
   The function already computes $A$, $B$, $\mathcal{X}$ and $\mathcal{W}$ with `robust_constraints`, and with `lqr` the terminal gain `K`, from your linear tuning, and the ancillary gain `K_e`, from the tube tuning.
   1. Build $\mathcal{E}$ with `robust_error_set`, for $A + BK_e$ and in the directions of the rows of $\mathcal{X}$, which are `X.A`, and of $\pm K_e$.
      `K_e` is a 1 × 3 matrix, so `K_e[0]` is its one row.
   2. Build the tightened constraints: $\tilde{\mathcal{X}}$ with `tighten`, and $\tilde u$ with `lp_max` in the two directions $\pm K_e$.
      Raise a `ValueError` if $\tilde{\mathcal{X}}$ is empty, which `X_tilde.is_empty` tells you, or if $\tilde u \le 0$.
   3. Build the terminal set $`\tilde{\mathcal{X}}_f`$ with `max_invariant_set`, as in Todo 2.2.
   4. Return `TubeSetup(A, B, K, K_e, W, E, X_tilde, u_tilde, Xf_tilde)`.

To check your sets and your measurement of Todo 3.1, run `pytest tests/test_tube.py -k "sets or linearization"`.
The first tests check, with one linear program per facet, that $\mathcal{E}$ is robustly invariant for $e_{k+1} = (A + BK_e)e_k + w_k$ and that $`\tilde{\mathcal{X}}_f`$ is invariant for $z_{k+1} = (A + BK)z_k$, in both directions.
The others check your error bound: a grid does not see what happens between its points, so they compute the error at 10 000 random states and inputs and check that it lies in $\mathcal{W}$.

**Todo 3.3.** Write the QP, in `TubeFilter.__init__` in `tsf/filters.py`, with CVXPY.
The variables and the parameters are declared for you:
- `Z` holds the nominal states, with $z_k$ in row `Z[k]`, and `V` holds the nominal inputs, with $v_k$ in row `V[k]`;
- `x0` is the measured state $x(t)$ and `u_D` is the steering the driver asks for.

The sets you built in Todo 3.2 are in `tube`.
Write the list `constraints` and the expression `cost` of the problem above.
Then run `pytest tests/test_tube.py`: all its tests should pass.
The last ones drive the tube filter in closed loop, and check that it keeps the `weaving` driver safe with the truck pointing either way along the corridor and that it never needs its backup with the `constant` driver.

**Todo 3.4.** Tune the tube filter.
The limit `angle_lim` trades the hitch angle that the filter allows against the steering $\tilde u$ that is left for the nominal plan.
The weights of $K_e$ decide how far the true state can drift from the nominal one, and so the size of $\mathcal{E}$.
Tune them by hand, as you would tune any MPC controller: start from your first tuning, change one value at a time, and watch what each change does to $\tilde u$, to the tightened hitch bound, which is the largest $\phi$ in $\tilde{\mathcal{X}}$, and to the accepted hitch angle, measured as in Todo 2.5.
You need not be exhaustive: stop once your tuning meets the specs below.

> _Hint_: `tube_setup(p, 12.0, -1, 0.25, tuning=tuning)` builds the sets of the reverse filter for the truck `p` in the 12 m corridor, with steps of 0.25 m.

> _Hint_: the tightened hitch bound is a linear program over $\tilde{\mathcal{X}}$, which `lp_max` solves.
> Catch the `ValueError` of Todo 3.2 for the tunings that leave nothing.

Then put your tuning in `default_tuning`.
It must meet the following specs:
- an accepted hitch angle of at least 20°;
- $\tilde u \ge 0.7\thinspace u_{\max}$ in reverse;
- no crash and no distance on the backup plan with the three drivers of `tsf_benchmark`.

**Todo 3.5.** Compare the tube filter with the linear filter.
1. Run `tsf_benchmark --filters linear tube`.
2. Run `tsf_play --filter tube` and reverse the 50 m of part 0 again.
   Switch between the linear and the tube filter with the buttons.
   Watch when each filter starts to correct your steering, and how much room each one leaves you.
   With the tube filter, the 3D view also draws in light blue the nominal path of the trailer's axle and the band around it in which the true axle stays, and the plot "Hitch angle" shows in teal the nominal hitch angle and the bounds that $\mathcal{E}$ puts around it.

Ask yourselves:
- Which filter needs its backup plan, and which one changes your steering more?
- What does the tube filter give up in exchange for its guarantee, and where does that come from?

> _Note_: there is no Deliverable for this comparison here: you will compare the three filters together in Deliverable 4.2.

**Deliverable 3.1.** Your design of the tube filter:
1. Your tuning ($N$, the weights $Q$ and $R$ of $K_e$, and `angle_lim`), and in a few sentences the changes you tried, what each did to $\tilde u$, the tightened hitch bound and the accepted hitch angle, and why you kept your final values.
2. The numbers that show that your tuning meets the three specs.

### Aside: how `robust_error_set` works

This aside is for the curious: nothing in the project depends on it.
The function needs two tools.

The first tool is the support function $h_\mathcal{S}(c) = \max_{s \in \mathcal{S}} c^\top s$ of a set $\mathcal{S}$, which you met above in the tightening.
The support function of the minimal robust invariant set can be computed without building the set: it is the sum $h(c) = \sum_i h_\mathcal{W}(A_e^{i\top} c)$, which `min_robust_invariant_support` computes.

The second tool is the *maximal robust invariant set*, which `max_robust_invariant_set` computes.
It is computed with the same iteration as the maximal invariant set, where only the pre-set changes: for the system $x_{k+1} = A_e x_k + w_k$ with $w_k \in \mathcal{W}$, the pre-set of $\lbrace x : Gx \le g \rbrace$ is $\lbrace x : GA_e x \le g - h_\mathcal{W}(G)\rbrace$, with $h_\mathcal{W}$ applied to each row of $G$.

With these two tools, the function builds $\mathcal{E}$ in three stages:
1. It computes $h(c)$ for each row $c$ of `D`.
2. It builds the polytope $\lbrace e : c^\top e \le 1.1\thinspace h(c) \text{ for each row } c \text{ of } D \rbrace$, which is 10% larger than the minimal set in each of these directions.
3. It returns the maximal robust invariant set inside this polytope.
   It contains the minimal robust invariant set, so it is not empty, and it is exactly invariant, unlike a truncated Minkowski sum.

## Part 4: the nonlinear filter

At the end of part 3, the tube filter kept its promise, but it left you less room than the linear filter.
It pays for its guarantee twice: its constraints are tightened for the worst linearization error, and it only allows angles at which the linear model is still good enough.
The truck itself can reverse with a far larger hitch angle, up to the jackknife angle of part 1.
In this part, you will build a filter that plans with the equations of part 1 themselves, so that no linearization error enters its predictions.

### How the nonlinear filter works

We go back to the problem of part 2 and replace each linear approximation in it by the true function.
The state is again $x = (p_y, \theta, \phi)$, and there is no nominal state any more.

**The model.**
We need the state 0.25 m of travel after $x_k$, with the steering $u_k$ held constant.
The equations of part 1 have no closed-form solution, so we integrate them numerically, with one step of the fourth-order Runge–Kutta method.
We write the result as

$$
x_{k+1} = F(x_k, u_k) ,
$$

and we call this model the *exact kinematics*: its only error is that of the numerical integration, which is negligible here.

**The constraints.**
The filter enforces the same three things as in part 2.
1. The steering stays within its limit: $\lvert u_k \rvert \le u_{\max}$.
2. The truck and the trailer stay inside the corridor.
   We now use the true lateral positions of the eight corners, which we write $y_1(x), \dots, y_8(x)$, with the same margin $m = 0.1$ m.
3. The hitch angle stays below 55°, a little under the 60° at which the hitch crashes.
   The model is now valid at any angle, so $\theta$ needs no bound, and $\phi$ no longer needs the 30° of part 2.

**The terminal set.**
The terminal controller is again an LQR $u = Kx$ of the linear model, with the weights $Q$ and $R$ of this filter's tuning.
The terminal set must be invariant under it for the model the filter plans with, which is now the exact kinematics.
The terminal set of part 2 is only invariant for the linear model, so we cannot reuse it.
The tools of part 3 give one that works.
The exact kinematics are the linear model plus the linearization error, $x_{k+1} = Ax_k + Bu_k + w_k$, with $w_k \in \mathcal{W}$ as long as the angles stay within `angle_lim` and the steering within $u_{\max}$.
We therefore take $`\mathcal{X}_f`$ as the maximal robust invariant set of $x_{k+1} = (A + BK)x_k + w_k$, $w_k \in \mathcal{W}$, inside $\mathcal{X} \cap \lbrace x : \lvert Kx\rvert \le u_{\max}\rbrace$, where $\mathcal{X}$ and $\mathcal{W}$ are those of part 3 for this filter's `angle_lim`.
This set keeps the angles and the steering where $\mathcal{W}$ was measured, and it is invariant for every error in $\mathcal{W}$, so it is invariant for the exact kinematics too.

**Checking invariance.**
This argument rests on $\mathcal{W}$, which was measured at sample points.
Researchers who applied the predictive safety filter to a racing car ([Tearle et al., 2021](https://arxiv.org/abs/2102.11907)) checked the invariance of their terminal set directly on the nonlinear model, and we provide a function that does the same: `invariance_violation(Xf, K, p, d, ds, width)`.
For every facet $a_j^\top x \le b_j$ of $\mathcal{X}_f$, it looks for the state of the set that leaves the facet the most after one step of the exact kinematics under $u = Kx$, by maximizing $a_j^\top F(x, Kx) - b_j$ over $x \in \mathcal{X}_f$, and it does the same for the corners against the walls.
It returns the largest of these values: the set passes the check when this value is at most $10^{-7}$, the tolerance of the tests.
These maximizations are not convex, so the function solves them with IPOPT from several starting points: a set that passes is very likely invariant, but this is not a proof.

**The optimization problem.**
Every 0.25 m of travel, the filter solves

$$
\begin{aligned}
\min_{u_0, \dots, u_{N-1}} \quad
& (u_0 - u_D)^2 + \varepsilon \sum_{k=0}^{N-1} u_k^2 \\
\text{s.t.} \quad
& x_0 = x(t), \quad x_{k+1} = F(x_k, u_k), \quad \lvert u_k\rvert \le u_{\max}, \\
& \lvert y_i(x_k) \rvert \le \tfrac{w}{2} - m \quad (i = 1, \dots, 8, \quad k = 1, \dots, N), \\
& \lvert\phi_k\rvert \le 55° \quad (k = 1, \dots, N), \\
& x_N \in \mathcal{X}_f .
\end{aligned}
$$

This problem is no longer a QP, because $F$ and the $y_i$ are nonlinear: it is a nonlinear program (NLP).
We will write it with scaly, as in the programming exercises, and solve it with IPOPT, a general-purpose solver for NLPs.
IPOPT is a local solver: it starts from a guess and improves it, and it can fail to find a plan although one exists.
The filter gives it the previous plan, shifted by one step, as the guess.

### What you have to do

All the code of this part is in `tsf/filters.py`.

**Todo 4.1.** Build the terminal set.
1. Choose a first tuning, in `default_tuning`.
   When `kind` is `"nonlinear"`, return a `Tuning` with $N = 40$, identity matrices for `Q` and `R`, and `angle_lim` at 15°, in radians.
   You will tune these values in Todo 4.3.
2. In `nonlinear_setup`, the function already computes $A$, $B$, $\mathcal{X}$ and $\mathcal{W}$ with `robust_constraints` and the gain $K$ with `lqr`.
   As in Todo 2.2, add the two rows $\pm Kx \le u_{\max}$ to $\mathcal{X}$.
   Then build $\mathcal{X}_f$ with `max_robust_invariant_set`, which is in `tsf/sets.py`, called with the matrix $A + BK$, the resulting set and $\mathcal{W}$, in this order.
   Return `LinearSetup(A, B, K, X, Xf)`.
3. Run `pytest tests/test_nonlinear.py -k terminal_set`.
   It checks that your set is robustly invariant for the linear model with errors in $\mathcal{W}$, and that it passes `invariance_violation`, in both directions.
4. Compute the invariance violation of your set and of the terminal set of part 2, in reverse.

> _Hint_: `lin = linear_setup(p, 12.0, -1, 0.25)` returns the sets of part 2 in reverse, with the terminal set in `lin.Xf` and the gain in `lin.K`, and `nonlinear_setup` is called in the same way.
> The check is then `invariance_violation(lin.Xf, lin.K, p, -1, 0.25, 12.0)`.

**Todo 4.2.** Write the NLP, in `NonlinearFilter.__init__`.
The following is declared or written for you:
- the variables: `X` holds the states, with $x_k$ in row `X[k]`, and `U` holds the inputs, with the scalar $u_k$ in `U[k]`;
- the parameters: `x0` is the measured state $x(t)$ and `u_D` is the steering the driver asks for;
- the function `step(x, u)`, which is $F(x, u)$, and the function `walls(x)`, which returns the lateral positions $y_i(x)$ of the corners;
- `xN`, which is $x_N$ in the coordinates of $\mathcal{X}_f$.
  $\mathcal{X}_f$ is computed for a truck that points along the corridor in the direction of $p_x$, and a truck that points the other way needs its state turned by half a turn first, which `xN` does: use it, not `X[N]`, in the terminal constraint, and `X` everywhere else;
- `Xf`, the terminal set of Todo 4.1;
- the bounds on the steering and on the hitch angle.

You write three things:
1. The list `eq` of the expressions that must be zero: $x_0 - x(t)$, and $x_{k+1} - F(x_k, u_k)$ for every step.
2. The list `ineq` of the inequality constraints: the corners of $x_1, \dots, x_N$ between the walls, and $x_N \in \mathcal{X}_f$, using `xN`.
   `sc.bounded(expr, lo=..., hi=...)` declares the constraint `lo <= expr <= hi`; if `lo=` or `hi=` is left out, that side is unbounded.
   In the code, $\tfrac{w}{2} - m$ is `half`.
3. The expression `cost`: `sc.sumsqr(U)` is the sum of the squares of the entries of `U`.

Then run `pytest tests/test_nonlinear.py`: all its tests should pass.
The last ones drive the nonlinear filter in closed loop and check that it keeps the `weaving` driver safe with the truck pointing either way along the corridor.

> _Hint_: apply `step` and `walls` to all the steps at once with `sc.vmap`: `sc.vmap(step, N)(X[:-1], U)` returns $F(x_k, u_k)$ for $k = 0, \dots, N-1$, one per row.
> A Python loop over the steps gives the same problem, but scaly then takes over a minute to compile it.
> Each entry of `eq` and `ineq` must be a scalar or a vector, so flatten a matrix expression with `.vec()`: `(X[1:] - sc.vmap(step, N)(X[:-1], U)).vec()`.

**Todo 4.3.** Tune the nonlinear filter.
Measure its accepted hitch angle as in Todo 2.5, against $N$, and try a few values of `angle_lim`.
Each new $N$ builds and compiles a new problem, which takes a few seconds, so try only a few values.
Ask yourselves:
- What limits the accepted angle: the terminal set, the horizon, the 55° bound or the jackknife angle of part 1?

Then put your tuning in `default_tuning`.
It must meet the following specs:
- an accepted hitch angle of at least 33°;
- a terminal set that passes `invariance_violation`, in both directions;
- no crash with the three drivers of `tsf_benchmark`.

**Todo 4.4.** Compare the three filters.
1. Run `tsf_benchmark --filters linear tube nonlinear`, and keep its table and its plots.
2. Run `tsf_play --filter nonlinear` and reverse the 50 m of part 0 one last time.
   Switch between the three filters with the buttons, and compare what each one lets you do with what you managed on your own in part 0.
3. Try to find a way of driving that makes the nonlinear filter fail.

**Deliverable 4.1.** Your design of the nonlinear filter:
1. The invariance violations of Todo 4.1, and in two or three sentences why the terminal set of part 2 fails the check and yours passes.
2. Your tuning ($N$, $Q$, $R$ and `angle_lim`), with the plot of Todo 4.3 and the answer to its question.
3. The numbers that show that your tuning meets the three specs.

**Deliverable 4.2.** The three filters compared:
1. The benchmark table and plots of Todo 4.4, with the three filters on the three drivers.
   This is the only benchmark table of the report for one trailer.
2. A comparison of their conservatism (the largest hitch angle, the smallest distance to a wall), of their use of the backup plan and of their changes to the steering, with which filter changes the driver's steering most on average, and why.
3. Which filter you would put in a real truck, and why.

## Bonus: two trailers

This section is a graded bonus, worth up to 2% as described in "Logistics".
A second trailer makes everything harder: the model has a second hitch angle, a second unstable mode in reverse and larger linearization errors.
The bonus is to make your nonlinear filter work with two trailers.

**The model with $n$ trailers.**
The state becomes $x = (p_y, \theta, \phi_1, \dots, \phi_n)$: $p_y$ and $\theta$ are now the lateral position of the axle and the heading of the last trailer, and the hitch angle $\phi_i$ is the heading of body $i-1$ minus the heading of trailer $i$, where body 0 is the truck.
The provided model, `step`, `walls`, `robust_constraints` and `invariance_violation` already handle any number of trailers.

**What you have to do.**
1. Make your code work for a truck `p` with any number of trailers.
2. Give `default_tuning` a tuning of the nonlinear filter for two trailers.
   The number of trailers is `len(p.trailers)`, and the state has `2 + len(p.trailers)` components.
3. Run `pytest tests/test_bonus.py`, which checks your terminal set with two trailers and drives your filter in closed loop.
4. Run `tsf_benchmark --trailers 2 --filters off nonlinear`, whose plots and recordings get the prefix `benchmark2`, and drive with `tsf_play --trailers 2 --filter nonlinear`.
   To watch the second hitch angle, add `/state.phi2_deg` to the hitch angle plot.

There are no questions: hand in your code, and in the report your two-trailer tuning, the invariance violations of its terminal set, and the benchmark table and plots of step 4 with a few sentences on what you see.

## Report and submission

- Write one report per group, in English, as a PDF of at most 15 pages, with every member's name and SCIPER number on the title page.
- Give the report one section per part with a heading per Deliverable, and answer the numbered items of each Deliverable in their order.
  The report answers every Deliverable; the Todos need not appear in it.
  Explain what you did and why, with the plots the commands produce or your own, and do not paste code.
  The bonus, if you do it, is one more section, within the 15 pages.
- Save the report as `report/report.pdf`, then run `tsf_make_submission --group X` with your group letters, such as `--group AC`.
  It writes `submission_groupX.zip` with the report and your code, without recordings and plots.
  Hand that file in on Moodle by Friday 8 January 2027 at 23:59.
- Make sure `pytest` passes before submitting, except `tests/test_bonus.py` if you do not do the bonus.

## After the project: the Ecublens Truck Simulator

Once your filters work, you can use them as a driving instructor in a truck-parking game.
It is optional and not evaluated: see [GAME.md](GAME.md).

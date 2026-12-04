# The Ecublens Truck Simulator

This is a game to play once your project is done.
It is optional and not graded: there is nothing to hand in.
You drive the truck of the project in a yard with four loading docks, and each job asks you to reverse the trailer into one of them.
Your own safety filter sits next to you as a driving instructor and takes the wheel when you are about to leave the dock's lane.
You can play without any filter, but the instructor only exists for the filters you have implemented.

## Getting started

Set up Foxglove as in the [Setup section of the handout](README.md#setup): the connection, the layout `foxglove/truck-safety-filter.json` and the extension `foxglove/truck-controls.foxe`.
Then start the game instead of the corridor:

```bash
conda activate mpc2026
tsf_play --map yard --filter nonlinear
```

`--filter` chooses the instructor you start with (`off`, `linear`, `tube` or `nonlinear`); without it you start with no instructor.
In Foxglove, open the "Ecublens Truck Simulator" tab of the layout.

![The game's tab at the start of job 1](figures/game-start.png)

The top row is what the driver sees:
- The "Driver's view" looks forward through the windscreen.
  Its first line of text is the job, and its second line is the time, the score, the metres the instructor drove for you and your speed.
- The "Left mirror" and "Right mirror" look back along the sides of the truck and the trailer.

The bottom row holds, from left to right:
- The "Drive" panel.
  The joystick's x axis steers, up to 35°, and its y axis sets the speed, up to 2 m/s: up is forward, down is reverse.
  Releasing it stops the truck.
  Below it, "reset" restarts the current job, "next job" starts the next one (after job 4 comes job 1 again), and the four filter buttons change the instructor or send it home ("no filter"); the active one is filled.
  The line at the bottom is the instructor's status: `ok` when it found a new plan, `backup (...)` or `no safe plan (...)` with the solver's status when it did not, and the reason of a crash.
- Two gauges: your speed, and the hitch angle between the truck and the trailer, which is a jackknife crash at 60°.
- Three status panels: "Job" (driving, parked, crashed or wrong dock), "Lane" (the dock whose lane the trailer is in, or "no lane") and "Instructor" (engaged or free).
- The "Yard" panel, the yard seen from above with north up, which follows the truck.

## Playing a job

Each job puts the truck at a start pose and names a dock.
The lane of that dock is painted green, the others white, and each dock has its number at the end of its lane.

| Job | Dock | Start |
|---|---|---|
| 1 | 1 | In line with the dock, about 40 m out: straight back. |
| 2 | 2 | Parallel to the lane but 10 m to its side: an S-manoeuvre. |
| 3 | 3 | Far out and at 45° to the lane. |
| 4 | 4 | At 90° to the lane of a narrow dock, between two parked trailers. |

![Job 4 seen in the Yard panel: the narrow dock between two parked trailers](figures/game-job4.png)

Drive forward around the yard as you like to line up, then reverse into the dock.
You have parked when the back of the trailer touches the dock's bumpers, the black strip on its back wall, at walking pace: at most 0.5 m/s, which is 1.8 km/h on the speed gauge.
The time starts when the truck first moves and stops when you park.

Everything else that touches something is a crash, which ends the job with a score of 0:
- touching the bumpers faster than 0.5 m/s, or with the truck instead of the trailer;
- touching a dock's side wall, a parked trailer or a wall of the yard;
- folding the trailer to 60° against the truck (a jackknife).

Parking at another dock than the job's is not a crash, but it also scores 0.
After a park or a crash the truck stays where it is until you press "reset" or "next job".

Two tips:
- A real driver has only the mirrors.
  Try to reverse with them alone, and keep the Yard panel as a help.
- The paths of the handout are drawn on the ground, like the guide lines of a parking camera: grey for where your current steering leads, green for the instructor's plan.

## The instructor

The instructor works only in the lanes.
A lane is the space between a dock's side walls, continued into the yard by 20 m of painted lines.
The "Lane" panel names the dock once the trailer's axle is between its lines and the trailer faces out of the dock, within 45°.

![Reversing into dock 1 with the instructor engaged](figures/game-engaged.png)

If you reverse in a lane and your filter finds a plan, the instructor engages: the lane's lines turn orange and the "Instructor" panel shows "engaged".
From then on your filter does what it does in the corridor: it leaves your steering alone when it is safe and changes it when it is not, and the cab turns orange while it does.
In the pictures here the driver steered the wrong way while entering the lane of dock 1, and the instructor is steering back.
The instructor lets go when you drive forward, when the trailer leaves the lane, or when you switch to another filter.
Everywhere else in the yard you drive on your own, and a jackknife is one wrong move away.

![The same moment in the status panels and the Yard panel](figures/game-engaged-yard.png)

The instructor only knows the lane's lines.
It does not know the bumpers, so slowing down for the touch is your job.

## The score

The score of a park is

$$1000 - 2T - 100|e_y| - 10|e_\theta| - 10D,$$

and never less than 0, where
- $T$ is the time in seconds;
- $e_y$ is the distance in metres from the trailer's axle to the centre line of the dock;
- $e_\theta$ is the angle in degrees between the trailer and the lane;
- $D$ is the distance in metres the instructor drove for you: the metres covered while it changed your steering by more than 1°, drove on the backup plan or braked.

A park where the instructor never drove for you ($D = 0$) earns 200 more points.
Playing with no filter counts, so the best scores come from parking fast, straight and on your own.
A crash or the wrong dock scores 0.

While you drive, the driver's view shows the score you would get if the truck were parked where it is now.
Far from the dock it is therefore 0, and it rises as you line up.

![A park at dock 1 with a score of 703](figures/game-parked.png)

The park above took $T = 25.0$ s, ended $0.96$ m from the centre line at $5.3°$, and the instructor drove $9.8$ m of it:

$$1000 - 2 \cdot 25.0 - 100 \cdot 0.96 - 10 \cdot 5.3 - 10 \cdot 9.8 = 1000 - 50 - 96 - 53 - 98 = 703.$$

The driver's view only shows the time, the instructor's metres and the total.
To see the other terms, add a "Raw Messages" panel on the topic `/game`: its fields `time_s`, `offset_m`, `angle_deg` and `instructor_m` are $T$, $e_y$, $e_\theta$ and $D$.

## How your filter is used

Your filters were written for one straight corridor along the x axis, and the game runs them unchanged.
Each dock's lane is a dead-end corridor with its own frame: the origin at the centre of the bumpers and the x axis along the lane, out of the dock.
While the instructor is engaged, the game hands your filter $x_\text{full}$ in that frame, $(R(-\psi)(p - o), \theta - \psi, \phi)$ for a dock at position $o$ with heading $\psi$, where $p = (p_x, p_y)$ and $R$ is a rotation matrix.
For your filter, the lane is then the corridor it has always known.

The only other change is the width.
Docks 1 to 3 are 11 m wide and dock 4 is 7 m wide, so the game builds your sets once for each width when it starts.
If a filter cannot build its sets for a width, the terminal says so at startup (a line starting with `no tube filter for the 7 m docks`, for example), and that filter never engages in those docks.

## Things to look at while you play

- Which of your filters accept the 7 m dock, and why does the width matter more to some filters than to others?
- Your filter does not know the parked trailers, the dock's back wall or the yard's walls.
  When does that matter, and what would it take to add the parked trailers to its constraints?
- Why does the instructor sometimes correct you the moment it engages, even when you were about to straighten out?

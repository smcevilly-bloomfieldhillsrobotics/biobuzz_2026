# BioBuzz Autonomous Planner

A to-scale FTC BIOBUZZ (2026-2027) field in the browser. Draw an Autonomous route step by step, see the robot drawn at
every step (with wall, HIVE and FLOWER checks and a time estimate), and turn it into Java OpModes. A small local server
lists the plans already in the robot code and saves new ones straight into it.

Made by FTC team 14790 (Cobras). The field is from the Competition Manual, Section 9 (Figures 9-2, 9-3, 9-12, 9-14) and
the Field Reset guide. Positions read off drawings are marked "approx" on the page.

## Files

| File | What it is |
|---|---|
| `index.html` | The page. |
| `planner.js` | All the planner code: field, robot, step simulation, Java generation. Used by the page and by the server. |
| `serve.js` | Local server (Node.js, no packages to install). Lists and saves plans. |
| `start_planner.command` | macOS: double-click to start the server and open the page. |
| `field.png`, `field.svg` | A blank to-scale field picture. |

## Run it

```
node doc/auto_planner/serve.js          # then open http://127.0.0.1:8765
```

On macOS you can double-click `start_planner.command` instead (the first time: right-click, Open). On Windows run the
`node` line in a terminal. Node.js comes from https://nodejs.org.

The page also works opened as a plain file, but then it can only download the Java files, not save them.

The server only answers this computer (127.0.0.1), refuses requests from other web sites, checks every plan, makes the
Java itself, and only writes the files listed below. It never writes `TeamPlanActions.java`.

## What it writes

Saving a plan named "Shoot Second" writes these into your OpMode folder:

| File | What it is |
|---|---|
| `BioBuzzPlanShootSecond.java` | The plan: the start pose and a list of `PlanStep`s. Plain data, no robot code. |
| `BioBuzzAutoPlanRedShootSecond.java`, `BioBuzzAutoPlanBlueShootSecond.java` | One Autonomous OpMode per alliance. |
| `PlanStep.java`, `PlanActions.java`, `PlanRunner.java` | Helper classes, the same for every plan. Written again on every save. |

None of these call any team's own code, so they compile in any FTC project.

## Making your robot do the steps

The OpModes run the plan with `PlanRunner`. For each step it calls a method on a `PlanActions` object, such as
`drive(step)`, `turn(step)` or `feed(step)`. In the plain `PlanActions`, every method only shows "not supported,
skipped" on the Driver Station and returns. So a plan always runs to the end, even if the robot can do none of its
steps. It fails softly. That is a safe way to check a new plan.

To make the robot move, write **one class of your own** named `TeamPlanActions`, in the same folder, that extends
`PlanActions`. Override only the steps your robot can do. `PlanRunner` finds the class by its name, so nothing else
needs changing, and the planner never writes over it.

```java
package org.firstinspires.ftc.teamcode;   // the same package as the plan files

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class TeamPlanActions extends PlanActions {

    public TeamPlanActions(LinearOpMode opMode) {
        super(opMode);
        // get your motors, servos, IMU, position sensor from opMode.hardwareMap here
    }

    @Override
    public void init(double x, double y, double headingDegrees, boolean blue) {
        // tell your position sensor where the robot is standing
    }

    @Override
    public void drive(PlanStep s) {
        // drive straight to s.x, s.y (field inches, already for this alliance), keep the heading,
        // give up after s.timeout seconds; return when done
    }

    @Override
    public void feed(PlanStep s) {
        // run the feeder for s.value seconds
    }
}
```

| Method | The step | Numbers |
|---|---|---|
| `init(x, y, heading, blue)` | before the start | where the robot stands |
| `drive(s)` | Drive to | `s.x`, `s.y` (inches); keep the current heading; `s.timeout` |
| `turn(s)` | Turn | `s.value` degrees, + = left; `s.timeout` |
| `push(s)` | Push forward to wall | `s.value` inches (- = back); stop when it stalls; `s.timeout` |
| `waitForCell(s)` | Wait for up CELL / IF up CELL seen | return true if seen in `s.timeout`, false if not (then the runner skips `s.skip` steps). Not overridden: true |
| `aim(s)`, `undoAim(s)` | Aim at CELL, Undo aim | `s.timeout` |
| `waitForShooter(s)` | Wait shooter speed | `s.timeout` |
| `feed(s)` | Shoot (feed) | `s.value` seconds |
| `shooter(s)`, `intake(s)` | on / off | `s.on` |
| `servoDown(s)`, `servoUp(s)` | arm down / up | `s.value` seconds to wait |
| `wiggle(s)` | Wiggle | `s.value` seconds |
| `stop()` | end of the plan | stop everything |

`PlanRunner` itself handles Pause, End, ELSE (skip) and the skips after a CELL wait. Steps marked "with N" on the
page are written just before step N with their wait set to 0, so they happen while step N runs.

If your code already runs Autonomous its own way (a state machine, Road Runner actions, Pedro path chains), skip
PlanRunner: read `BioBuzzPlan<Name>.steps()` and turn each `PlanStep` into your own action. Team 14790 does that in
`BioBuzzPlanAdapter.java`, with its style set to `biobuzz14790` (below).

## Settings

Make a file `planner.config.json` next to `serve.js` (optional):

```json
{
  "codeDir": "../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode",
  "style": "generic"
}
```

- `codeDir`: your OpMode folder, relative to this folder or absolute. The default is shown above. The Java package
  is worked out from the folder (the part after `/java/`). If your folder is laid out differently, add
  `"package": "your.package"`.
- `style`: how the two OpModes run the plan. `generic` (the default) uses PlanRunner and TeamPlanActions.
  `biobuzz14790` uses team 14790's own engine and only compiles in their code.

`PLANNER_CODE_DIR`, `PLANNER_STYLE` and `PORT` in the environment override the file.

Opened as a plain file, without the server, the page writes the generic style. Type your Java package next to
"Make Java files (download)".

## Field frame

Origin = the corner of tile A1 (audience side, RED half). +X toward column F, +Y toward row 6 (the rear wall),
heading 0 = facing +X, counter-clockwise positive, inches. The robot pose is its centre; the arrow is its front.
Plans are written for RED; BLUE is the same plan turned half a turn about the field centre.

## Check before you trust it

- Robot size, flower remover size and FLOWER size are fields on the page. Ours are the defaults.
- The HIVE frame outline and the CELL boxes are approx. A short robot may fit under the frame between its legs.
- The time estimate counts every wait at its full timeout.
- If your build shrinks the app (`minifyEnabled true`, not the FTC default), keep `TeamPlanActions`, because it is
  only found by name.

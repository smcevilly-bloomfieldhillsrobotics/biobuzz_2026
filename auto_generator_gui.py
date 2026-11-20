import tkinter as tk
from tkinter import ttk, messagebox
import json
import os

class AutoGeneratorGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("BioBuzz FTC Autonomous Path & Action Generator")
        self.root.geometry("900x700")
        self.root.configure(bg="#1e2029")

        style = ttk.Style()
        style.theme_use("clam")

        # Title
        title_lbl = tk.Label(root, text="BioBuzz FTC Autonomous Code & Path Generator", font=("Arial", 16, "bold"), bg="#1e2029", fg="#00e676")
        title_lbl.pack(pady=10)

        # Main Container
        main_frame = tk.Frame(root, bg="#1e2029")
        main_frame.pack(fill=tk.BOTH, expand=True, padx=15, pady=10)

        # Left Panel: Configuration & Actions
        left_panel = tk.Frame(main_frame, bg="#2b2e38", padx=10, pady=10)
        left_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=False, padx=5)

        tk.Label(left_panel, text="OpMode Configuration", font=("Arial", 12, "bold"), bg="#2b2e38", fg="#ffffff").pack(anchor="w", pady=5)

        tk.Label(left_panel, text="OpMode Name:", bg="#2b2e38", fg="#b0bec5").pack(anchor="w")
        self.name_entry = tk.Entry(left_panel, width=25, font=("Arial", 10))
        self.name_entry.insert(0, "CustomAutoOpMode")
        self.name_entry.pack(anchor="w", pady=2)

        tk.Label(left_panel, text="Alliance Color:", bg="#2b2e38", fg="#b0bec5").pack(anchor="w", pady=(5, 0))
        self.alliance_var = tk.StringVar(value="Red")
        alliance_cb = ttk.Combobox(left_panel, textvariable=self.alliance_var, values=["Red", "Blue"], width=23, state="readonly")
        alliance_cb.pack(anchor="w", pady=2)

        tk.Label(left_panel, text="Start Position (X, Y, Heading°):", bg="#2b2e38", fg="#b0bec5").pack(anchor="w", pady=(10, 0))

        pos_frame = tk.Frame(left_panel, bg="#2b2e38")
        pos_frame.pack(anchor="w", pady=2)

        tk.Label(pos_frame, text="X:", bg="#2b2e38", fg="#ffffff").grid(row=0, column=0)
        self.x_entry = tk.Entry(pos_frame, width=6, font=("Arial", 10))
        self.x_entry.insert(0, "63.0")
        self.x_entry.grid(row=0, column=1, padx=2)

        tk.Label(pos_frame, text="Y:", bg="#2b2e38", fg="#ffffff").grid(row=0, column=2)
        self.y_entry = tk.Entry(pos_frame, width=6, font=("Arial", 10))
        self.y_entry.insert(0, "9.0")
        self.y_entry.grid(row=0, column=3, padx=2)

        tk.Label(pos_frame, text="H°:", bg="#2b2e38", fg="#ffffff").grid(row=0, column=4)
        self.h_entry = tk.Entry(pos_frame, width=6, font=("Arial", 10))
        self.h_entry.insert(0, "90.0")
        self.h_entry.grid(row=0, column=5, padx=2)

        tk.Label(left_panel, text="Action Sequence Builder:", font=("Arial", 12, "bold"), bg="#2b2e38", fg="#ffffff").pack(anchor="w", pady=(15, 5))

        self.actions_listbox = tk.Listbox(left_panel, width=32, height=12, font=("Courier", 10), bg="#1e2029", fg="#00e676", selectbackground="#37474f")
        self.actions_listbox.pack(anchor="w", pady=5)

        # Default actions
        self.actions_listbox.insert(tk.END, "1. Shoot Preload (Target Vel: 1450)")
        self.actions_listbox.insert(tk.END, "2. Drive to Corner (10.5, 10.5, 270°)")
        self.actions_listbox.insert(tk.END, "3. Run Intake for 2000ms")
        self.actions_listbox.insert(tk.END, "4. Return to Shoot Pose (55, 128, 270°)")
        self.actions_listbox.insert(tk.END, "5. Shoot Second Load")
        self.actions_listbox.insert(tk.END, "6. Park in Zone")

        btn_frame = tk.Frame(left_panel, bg="#2b2e38")
        btn_frame.pack(anchor="w", pady=5)

        tk.Button(btn_frame, text="Add Shoot", bg="#37474f", fg="#ffffff", command=self.add_shoot).grid(row=0, column=0, padx=2, pady=2)
        tk.Button(btn_frame, text="Add Waypoint", bg="#37474f", fg="#ffffff", command=self.add_waypoint).grid(row=0, column=1, padx=2, pady=2)
        tk.Button(btn_frame, text="Add Intake", bg="#37474f", fg="#ffffff", command=self.add_intake).grid(row=1, column=0, padx=2, pady=2)
        tk.Button(btn_frame, text="Add Delay", bg="#37474f", fg="#ffffff", command=self.add_delay).grid(row=1, column=1, padx=2, pady=2)
        tk.Button(btn_frame, text="Remove Selected", bg="#b71c1c", fg="#ffffff", command=self.remove_action).grid(row=2, column=0, columnspan=2, sticky="ew", pady=5)

        generate_btn = tk.Button(left_panel, text="Generate Kotlin Code", bg="#00e676", fg="#000000", font=("Arial", 11, "bold"), command=self.generate_code)
        generate_btn.pack(anchor="w", fill=tk.X, pady=(15, 5))

        # Right Panel: Generated Code Output
        right_panel = tk.Frame(main_frame, bg="#2b2e38", padx=10, pady=10)
        right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=5)

        tk.Label(right_panel, text="Generated Kotlin OpMode Code", font=("Arial", 12, "bold"), bg="#2b2e38", fg="#ffffff").pack(anchor="w", pady=5)

        self.code_text = tk.Text(right_panel, font=("Consolas", 10), bg="#13161f", fg="#e5e7eb", insertbackground="#ffffff")
        self.code_text.pack(fill=tk.BOTH, expand=True, pady=5)

        # Initial code generation
        self.generate_code()

    def add_shoot(self):
        self.actions_listbox.insert(tk.END, "• Shoot Elements (Duration: 4000ms, Vel: 1450)")

    def add_waypoint(self):
        self.actions_listbox.insert(tk.END, "• Drive to Pose (X: 55.0, Y: 128.0, Heading: 270°)")

    def add_intake(self):
        self.actions_listbox.insert(tk.END, "• Run Dual Intakes Inward (2000ms)")

    def add_delay(self):
        self.actions_listbox.insert(tk.END, "• Delay (Duration: 1000ms)")

    def remove_action(self):
        selected = self.actions_listbox.curselection()
        if selected:
            self.actions_listbox.delete(selected[0])

    def generate_code(self):
        opname = self.name_entry.get().strip() or "CustomAutoOpMode"
        alliance = self.alliance_var.get()
        is_blue = (alliance == "Blue")

        try:
            startX = float(self.x_entry.get())
            startY = float(self.y_entry.get())
            startH = float(self.h_entry.get())
        except ValueError:
            startX, startY, startH = 63.0, 9.0, 90.0

        actions = self.actions_listbox.get(0, tk.END)

        code = f"""package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.*
import java.util.OptionalDouble

/**
 * Generated Autonomous OpMode: {opname}
 * Alliance: {alliance}
 * Start Pose: ({startX}, {startY}, {startH}°)
 */
@Autonomous(name = "{opname}", group = "Generated", preselectTeleOp = "BioBuzz Mecanum Teleop (Pedro)")
class {opname} : NextOpMode() {{

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Initializing {opname}"
    private val poseFactory = PoseFactory.degrees()

    // Start Pose defined from Generator GUI
    private val startPose: Pose = poseFactory.of({startX}, {startY}, {startH})
    private val validTagIds: IntRange = { "38..45" if is_blue else "30..37" }

    override fun onInit() {{
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)

        val pedroMecanum = robot.createPedroMecanum(hardwareMap)
        val pinpointLocalizer = PinpointLocalizer(hardwareMap, PinpointConfig {{ c ->
            c.name.set(PedroConstants.PINPOINT_DEVICE_NAME)
            c.xPodDirection.set(PedroConstants.X_POD_DIRECTION)
            c.yPodDirection.set(PedroConstants.Y_POD_DIRECTION)
            c.xPodOffset.set(PedroConstants.X_POD_OFFSET_MM)
            c.yPodOffset.set(PedroConstants.Y_POD_OFFSET_MM)
            c.offsetUnits.set(DistanceUnit.MM)
            if (PedroConstants.USE_CUSTOM_TICKS_PER_INCH) {{
                c.ticksPerUnit.set(OptionalDouble.of(PedroConstants.CUSTOM_TICKS_PER_INCH))
                c.encoderResolutionUnit.set(DistanceUnit.INCH)
            }}
        }})

        follower = Follower(pinpointLocalizer, pedroMecanum, PedroAlgorithm())
        follower.setPose(startPose)

        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        intakeLauncher = IntakeLauncherSubsystem(robot)
        telemetrySubsystem = TelemetrySubsystem(telemetry)

        telemetry.addData("Status", "{opname} Initialized.")
        telemetry.addData("Start Pose", "(%.2f, %.2f, %.1f°)", startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()))
        telemetry.update()
    }}

    override fun onInitLoop() {{
        aimingSubsystem.update(null)
        follower.setPose(startPose)
        val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        telemetry.addData("Status", "Ready for Match Start")
        if (target != null && target.isValid) {{
            telemetry.addData("AprilTag Preview", "Tag #{{target.id}} | Dist: %.1f\\\" | Offset: %.1f°", target.distanceInches, target.txDegrees)
        }} else {{
            telemetry.addData("AprilTag Preview", "Searching for alliance tags...")
        }}
        telemetry.update()
    }}

    override fun onStartCommand(): NextCommand = series(
"""

        for act in actions:
            if "Shoot" in act:
                code += f"""        // Action: {act}
        instant {{ currentStep = "{act}" }},
        LaunchRoutineCommand(
            robot = robot,
            durationMs = 4000L,
            targetVelocity = IntakeLauncherSubsystem.TARGET_VELOCITY,
            minVelocity = IntakeLauncherSubsystem.MIN_VELOCITY,
            tagValidator = {{ true }},
            onStatusUpdate = {{ currentStep = it }},
            onStart = {{ currentStep = "Spinning up flywheels..." }}
        ),
"""
            elif "Intake" in act:
                code += f"""        // Action: {act}
        instant {{
            currentStep = "{act}"
            robot.intake?.power = 1.0
            robot.intake2?.power = -1.0
        }},
        delay(2000L),
        instant {{ robot.intake?.power = 0.0; robot.intake2?.power = 0.0 }},
"""
            elif "Drive" in act or "Waypoint" in act:
                code += f"""        // Action: {act}
        instant {{ currentStep = "{act}" }},
        followPath(follower, Paths.line(follower.pose(), poseFactory.of(55.0, 128.0, 270.0)).constant(Math.toRadians(270.0))),
"""
            elif "Delay" in act:
                code += f"""        // Action: {act}
        delay(1000L),
"""
            elif "Park" in act:
                code += f"""        // Action: {act}
        instant {{ currentStep = "{act}" }},
        followPath(follower, Paths.line(follower.pose(), poseFactory.of(12.0, 94.0, 270.0)).constant(Math.toRadians(270.0))),
"""

        code += """        instant { currentStep = "Autonomous Complete & Parked!" }
    )

    override fun onLoop() {
        follower.update()
        aimingSubsystem.update(null)
        val pose = follower.pose()
        telemetry.addData("Auto Step", currentStep)
        telemetry.addData("Position", "(%.2f, %.2f, %.1f°)", pose.x(), pose.y(), Math.toDegrees(pose.heading()))
        telemetry.update()
    }
}
"""

        self.code_text.delete(1.0, tk.END)
        self.code_text.insert(tk.END, code)

if __name__ == "__main__":
    root = tk.Tk()
    app = AutoGeneratorGUI(root)
    root.mainloop()

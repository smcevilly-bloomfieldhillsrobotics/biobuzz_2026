# -*- coding: utf-8 -*-

import tkinter as tk

from tkinter import ttk, messagebox

import math



class VisualAutoGeneratorGUI:

    def __init__(self, root):

        self.root = root

        self.root.title("BioBuzz Visual FTC Autonomous Path & Action Builder")

        self.root.geometry("1350x850")

        self.root.configure(bg="#1e2029")



        # Field dimensions (144" x 144")

        self.canvas_size = 650

        self.field_size = 144.0

        self.scale = self.canvas_size / self.field_size  # ~4.51 px per inch



        # Robot State

        self.robot_x = 63.0

        self.robot_y = 9.0

        self.robot_heading = 90.0  # degrees

        self.waypoints = [

            {"x": 63.0, "y": 9.0, "heading": 90.0, "action": "Shoot Preload (Base Vel: 1450)"},

            {"x": 10.5, "y": 10.5, "heading": 270.0, "action": "Corner Intake (2000ms)"},

            {"x": 55.0, "y": 128.0, "heading": 270.0, "action": "Opposite Shoot (Second Load)"},

            {"x": 12.0, "y": 94.0, "heading": 270.0, "action": "Park in Tile 25"}

        ]

        self.selected_waypoint_idx = None

        self.dragging = False



        # Main Layout Frames

        main_layout = tk.Frame(root, bg="#1e2029")

        main_layout.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)



        # Left Column: Interactive Field Canvas

        canvas_frame = tk.Frame(main_layout, bg="#2b2e38", padx=10, pady=10)

        canvas_frame.pack(side=tk.LEFT, fill=tk.BOTH, padx=5)



        tk.Label(canvas_frame, text="Interactive Field Canvas (Click & Drag Robot to Waypoints)", font=("Arial", 11, "bold"), bg="#2b2e38", fg="#ffffff").pack(anchor="w", pady=(0, 5))



        self.canvas = tk.Canvas(canvas_frame, width=self.canvas_size, height=self.canvas_size, bg="#13161f", highlightthickness=2, highlightbackground="#3e4354")

        self.canvas.pack()

        self.canvas.bind("<Button-1>", self.on_canvas_click)

        self.canvas.bind("<B1-Motion>", self.on_canvas_drag)

        self.canvas.bind("<ButtonRelease-1>", self.on_canvas_release)



        # Instructions

        inst_text = "• Click and drag the red robot square to any field location.\n• Use buttons below to add/remove waypoints and actions."

        tk.Label(canvas_frame, text=inst_text, font=("Arial", 9), bg="#2b2e38", fg="#9ca3af", justify=tk.LEFT).pack(anchor="w", pady=5)



        # Middle Column: Waypoints & Actions Editor

        editor_frame = tk.Frame(main_layout, bg="#2b2e38", padx=10, pady=10)

        editor_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=False, padx=5)



        tk.Label(editor_frame, text="Autonomous Route Steps", font=("Arial", 11, "bold"), bg="#2b2e38", fg="#ffffff").pack(anchor="w", pady=(0, 5))





        self.waypoint_listbox = tk.Listbox(editor_frame, width=38, height=18, font=("Courier", 9), bg="#13161f", fg="#00e676", selectbackground="#37474f")

        self.waypoint_listbox.pack(pady=5)



        head_frame = tk.Frame(editor_frame, bg="#2b2e38")

        head_frame.pack(fill=tk.X, pady=2)

        tk.Label(head_frame, text="Robot Heading (�):", bg="#2b2e38", fg="#ffffff").pack(side=tk.LEFT)

        self.heading_var = tk.DoubleVar(value=90.0)

        heading_entry = tk.Entry(head_frame, textvariable=self.heading_var, width=8)

        heading_entry.pack(side=tk.LEFT, padx=5)

        heading_entry.bind('<KeyRelease>', self.on_heading_change)



        self.waypoint_listbox.bind('<<ListboxSelect>>', self.on_waypoint_select)



        wp_btn_frame = tk.Frame(editor_frame, bg="#2b2e38")

        wp_btn_frame.pack(fill=tk.X, pady=5)



        tk.Button(wp_btn_frame, text="Add Current Pos", bg="#37474f", fg="#ffffff", command=self.add_waypoint).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        tk.Button(wp_btn_frame, text="Update Selected", bg="#0284c7", fg="#ffffff", command=self.update_waypoint).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        tk.Button(wp_btn_frame, text="Delete", bg="#b71c1c", fg="#ffffff", command=self.delete_waypoint).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)



        # Action Type selector for selected waypoint

        tk.Label(editor_frame, text="Action for Selected Step:", bg="#2b2e38", fg="#b0bec5").pack(anchor="w", pady=(10, 2))

        self.action_var = tk.StringVar(value="Shoot Preload")

        action_cb = ttk.Combobox(editor_frame, textvariable=self.action_var, values=[

            "Shoot Preload",

            "Corner Intake (2s)",

            "Opposite Shoot",

            "Drive to Pose",

            "Park in Zone",

            "Delay (1000ms)",

            "Push forward to wall",

            "Wait for up CELL",

            "IF up CELL seen",

            "ELSE (CELL not seen)",

            "END IF",

            "Aim at CELL",

            "Undo aim",

            "Wait shooter speed",

            "Shoot (feed)",

            "Shooter on",

            "Shooter off",

            "Intake on",

            "Intake off",

            "Servo down",

            "Servo up",

            "Wiggle",

            "End (stop here)"

        ], width=35, state="readonly")

        action_cb.pack(anchor="w", pady=2)

        action_cb.bind("<<ComboboxSelected>>", self.on_action_change)



        # Export button frame

        export_frame = tk.Frame(editor_frame, bg="#2b2e38")

        export_frame.pack(fill=tk.X, pady=5)

        tk.Button(export_frame, text="Export JSON", bg="#37474f", fg="#ffffff", command=self.export_json).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        tk.Button(export_frame, text="Import JSON", bg="#37474f", fg="#ffffff", command=self.import_json).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)




        # Animation Frame
        anim_frame = tk.Frame(editor_frame, bg="#2b2e38")
        anim_frame.pack(fill=tk.X, pady=5)
        self.btn_animate = tk.Button(anim_frame, text="▶ Play Timelapse", bg="#059669", fg="#ffffff", font=("Arial", 10, "bold"), command=self.play_timelapse)
        self.btn_animate.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        # Right Column: Generated Code Output

        code_frame = tk.Frame(main_layout, bg="#2b2e38", padx=10, pady=10)

        code_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=5)



        tk.Label(code_frame, text="Generated Kotlin OpMode Code", font=("Arial", 11, "bold"), bg="#2b2e38", fg="#ffffff").pack(anchor="w", pady=(0, 5))



        self.code_text = tk.Text(code_frame, font=("Consolas", 9), bg="#13161f", fg="#e5e7eb", insertbackground="#ffffff")

        self.code_text.pack(fill=tk.BOTH, expand=True, pady=5)



        # Bottom Bar: OpMode Config & Generation

        bottom_frame = tk.Frame(root, bg="#2b2e38", padx=15, pady=10)

        bottom_frame.pack(fill=tk.X, padx=15, pady=(0, 15))



        tk.Label(bottom_frame, text="OpMode Name:", bg="#2b2e38", fg="#ffffff").pack(side=tk.LEFT, padx=5)

        self.name_entry = tk.Entry(bottom_frame, width=20, font=("Arial", 10))

        self.name_entry.insert(0, "VisualCustomAutoOpMode")

        self.name_entry.pack(side=tk.LEFT, padx=5)



        tk.Label(bottom_frame, text="Alliance:", bg="#2b2e38", fg="#ffffff").pack(side=tk.LEFT, padx=5)

        self.alliance_var = tk.StringVar(value="Red")

        alliance_cb = ttk.Combobox(bottom_frame, textvariable=self.alliance_var, values=["Red", "Blue"], width=8, state="readonly")

        alliance_cb.pack(side=tk.LEFT, padx=5)



        generate_btn = tk.Button(bottom_frame, text="Generate & Export Kotlin Code", bg="#00e676", fg="#000000", font=("Arial", 10, "bold"), command=self.generate_code)

        generate_btn.pack(side=tk.RIGHT, padx=5)



        self.redraw_field()

        self.update_listbox()

        self.generate_code()



    def field_to_canvas(self, x, y):

        cx = x * self.scale

        cy = (self.field_size - y) * self.scale

        return cx, cy



    def canvas_to_field(self, cx, cy):

        x = cx / self.scale

        y = self.field_size - (cy / self.scale)

        return max(0.0, min(144.0, x)), max(0.0, min(144.0, y))





    def draw_robot(self, x, y, heading, is_active=False, arm_down=False):

        import math

        c = math.cos(math.radians(heading))

        s = math.sin(math.radians(heading))



        def tf(f, l):

            fx = x + f * c - l * s

            fy = y + f * s + l * c

            return self.field_to_canvas(fx, fy)



        L = 16.875 / 2

        W = 15.25 / 2

        e = 2.0 / 2



        body = [tf(L, W), tf(L, -W), tf(-L, -W), tf(-L, W)]

        ext = [tf(e, W), tf(e, W + 0), tf(-e, W + 0), tf(-e, W)]

        nose = [tf(L + 3, 0), tf(L - 2, 3), tf(L - 2, -3)]



        fill_color = "#ffcc00" if is_active else "#99ccff"

        stipple = "" if is_active else "gray50"



        if arm_down:

            armOut, armWidth, armOffset = 3.25, 6.0, 0.0

            arm = [tf(L + armOut, armOffset + armWidth / 2), tf(L + armOut, armOffset - armWidth / 2),

                   tf(L, armOffset - armWidth / 2), tf(L, armOffset + armWidth / 2)]

            arm_flat = [coord for pt in arm for coord in pt]

            self.canvas.create_polygon(arm_flat, fill="#e2367a", outline="#990000", width=2)



        body_flat = [coord for pt in body for coord in pt]

        self.canvas.create_polygon(body_flat, fill=fill_color, outline="#886600", width=2, stipple=stipple)



        ext_flat = [coord for pt in ext for coord in pt]

        self.canvas.create_polygon(ext_flat, fill="#886600", outline="#886600")



        nose_flat = [coord for pt in nose for coord in pt]

        self.canvas.create_polygon(nose_flat, fill="#000000", outline="#000000")



    def draw_static_field(self):

        zones = [

            {"x": 0, "y": 96.5, "w": 11, "h": 23, "color": "#ee3333", "label": "load"},

            {"x": 133, "y": 24.5, "w": 11, "h": 23, "color": "#3366ee", "label": "load"},

            {"x": 0, "y": 0, "w": 23, "h": 2, "color": "#ee3333", "label": "garden"},

            {"x": 121, "y": 142, "w": 23, "h": 2, "color": "#3366ee", "label": "garden"},

        ]

        for z in zones:

            x1, y1 = self.field_to_canvas(z["x"], z["y"] + z["h"])

            x2, y2 = self.field_to_canvas(z["x"] + z["w"], z["y"])

            self.canvas.create_rectangle(x1, y1, x2, y2, fill=z["color"], stipple="gray25", outline=z["color"], width=2)

            self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text=z["label"], fill=z["color"], font=("Arial", 8))



        flowers = [{"wall": "rear", "at": 48}, {"wall": "blue", "at": 96}, {"wall": "audience", "at": 96}, {"wall": "red", "at": 48}]

        d, w = 4.9, 5.9 / 2

        for f in flowers:

            if f["wall"] == "rear": x0, y0, x1, y1 = f["at"] - w, 144.0 - d, f["at"] + w, 144.0

            elif f["wall"] == "audience": x0, y0, x1, y1 = f["at"] - w, 0, f["at"] + w, d

            elif f["wall"] == "red": x0, y0, x1, y1 = 0, f["at"] - w, d, f["at"] + w

            else: x0, y0, x1, y1 = 144.0 - d, f["at"] - w, 144.0, f["at"] + w

            cx1, cy1 = self.field_to_canvas(x0, y1)

            cx2, cy2 = self.field_to_canvas(x1, y0)

            self.canvas.create_rectangle(cx1, cy1, cx2, cy2, fill="#44cc44", outline="#226600", width=2, stipple="gray50")

            self.canvas.create_oval((cx1+cx2)/2 - 5, (cy1+cy2)/2 - 5, (cx1+cx2)/2 + 5, (cy1+cy2)/2 + 5, fill="#eeee33", outline="#888800")



        hx1, hy1 = self.field_to_canvas(47.0, 46.0+52.0)

        hx2, hy2 = self.field_to_canvas(47.0+50.0, 46.0)

        self.canvas.create_rectangle(hx1, hy1, hx2, hy2, fill="", outline="#555555", width=2, dash=(6,4))

        self.canvas.create_text((hx1+hx2)/2, hy1-10, text="HIVE frame", fill="#555555", font=("Arial", 10))



        cells = [

            {"x": 50, "y": 80, "w": 19, "h": 17.5, "color": "#ee3333", "up": False, "tags": "30-33"},

            {"x": 49, "y": 52.5, "w": 19.5, "h": 17.5, "color": "#ee3333", "up": True, "tags": "34-37"},

            {"x": 74.5, "y": 74, "w": 21, "h": 18.5, "color": "#3366ee", "up": True, "tags": "42-45"},

            {"x": 74.5, "y": 47, "w": 21, "h": 17, "color": "#3366ee", "up": False, "tags": "38-41"},

        ]

        for c in cells:

            x1, y1 = self.field_to_canvas(c["x"], c["y"]+c["h"])

            x2, y2 = self.field_to_canvas(c["x"]+c["w"], c["y"])

            stip = "gray50" if c["up"] else "gray12"

            wid = 3 if c["up"] else 1

            self.canvas.create_rectangle(x1, y1, x2, y2, fill=c["color"], stipple=stip, outline=c["color"], width=wid)

            t = "UP" if c["up"] else "down"

            self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text=f"{t} tags {c['tags']}", font=("Arial", 8, "bold" if c["up"] else "normal"))



    def redraw_field(self):

        self.canvas.delete("all")



        for col in range(6):

            for row in range(6):

                x1, y1 = self.field_to_canvas(col * 24.0, (row + 1) * 24.0)

                x2, y2 = self.field_to_canvas((col + 1) * 24.0, row * 24.0)

                fill_color = "#2b2e38" if (col + row) % 2 == 0 else "#232630"

                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill_color, outline="#3e4354")

                t_num = row * 6 + col + 1

                self.canvas.create_text(x1 + 14, y1 + 12, text=f"T{t_num}", fill="#545b70", font=("Arial", 8))



        self.draw_static_field()



        if len(self.waypoints) > 1:

            pts = []

            for wp in self.waypoints:

                cx, cy = self.field_to_canvas(wp["x"], wp["y"])

                pts.extend([cx, cy])

            self.canvas.create_line(pts, fill="#00e676", width=2, dash=(4, 2))



        for idx, wp in enumerate(self.waypoints):

            self.draw_robot(wp["x"], wp["y"], wp["heading"], is_active=(idx == self.selected_waypoint_idx), arm_down=("Servo down" in wp.get("action", "")))

            cx, cy = self.field_to_canvas(wp["x"], wp["y"])

            self.canvas.create_text(cx, cy - 14, text=f"#{idx+1}", fill="#ffffff", font=("Arial", 8, "bold"))



        if self.selected_waypoint_idx is None:

            self.draw_robot(self.robot_x, self.robot_y, self.robot_heading, is_active=True)



    def on_canvas_click(self, event):

        fx, fy = self.canvas_to_field(event.x, event.y)

        self.robot_x, self.robot_y = round(fx, 1), round(fy, 1)

        self.redraw_field()



    def on_canvas_drag(self, event):

        fx, fy = self.canvas_to_field(event.x, event.y)

        self.robot_x, self.robot_y = round(fx, 1), round(fy, 1)

        self.redraw_field()



    def on_canvas_release(self, event):

        pass



    def update_listbox(self):

        self.waypoint_listbox.delete(0, tk.END)

        for idx, wp in enumerate(self.waypoints):

            line = f"#{idx+1}: ({wp['x']:4.1f}, {wp['y']:4.1f}) @ {wp['heading']:3.0f}°"

            self.waypoint_listbox.insert(tk.END, line)

            self.waypoint_listbox.insert(tk.END, f"    ↳ {wp['action']}")





    def on_heading_change(self, event):

        try:

            self.robot_heading = self.heading_var.get()

            if self.selected_waypoint_idx is not None:

                self.waypoints[self.selected_waypoint_idx]["heading"] = self.robot_heading

            self.redraw_field()

        except tk.TclError:

            pass



    def on_waypoint_select(self, event):


        selection = self.waypoint_listbox.curselection()

        if selection:

            idx = selection[0] // 2  # Each waypoint takes 2 lines in listbox

            self.selected_waypoint_idx = idx

            wp = self.waypoints[idx]

            self.robot_x, self.robot_y = wp["x"], wp["y"]

            self.robot_heading = wp["heading"]

            self.action_var.set(wp["action"].split(" (")[0])

            self.redraw_field()



    def on_action_change(self, event):

        if self.selected_waypoint_idx is not None:

            new_act = self.action_var.get()

            self.waypoints[self.selected_waypoint_idx]["action"] = new_act

            self.update_listbox()



    def add_waypoint(self):

        new_wp = {"x": self.robot_x, "y": self.robot_y, "heading": self.robot_heading, "action": self.action_var.get()}

        self.waypoints.append(new_wp)

        self.selected_waypoint_idx = len(self.waypoints) - 1

        self.update_listbox()

        self.redraw_field()

        self.generate_code()



    def update_waypoint(self):

        if self.selected_waypoint_idx is not None:

            self.waypoints[self.selected_waypoint_idx]["x"] = self.robot_x

            self.waypoints[self.selected_waypoint_idx]["y"] = self.robot_y

            self.waypoints[self.selected_waypoint_idx]["heading"] = self.robot_heading

            self.waypoints[self.selected_waypoint_idx]["action"] = self.action_var.get()

            self.update_listbox()

            self.redraw_field()

            self.generate_code()



    def delete_waypoint(self):

        if self.selected_waypoint_idx is not None and len(self.waypoints) > 1:

            self.waypoints.pop(self.selected_waypoint_idx)

            self.selected_waypoint_idx = max(0, self.selected_waypoint_idx - 1)

            self.update_listbox()

            self.redraw_field()

            self.generate_code()



    def generate_code(self):

        opname = self.name_entry.get().strip() or "VisualCustomAutoOpMode"

        alliance = self.alliance_var.get()

        is_blue = (alliance == "Blue")

        valid_tags = "38..45" if is_blue else "30..37"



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

 * Visually Generated Autonomous OpMode: {opname}

 * Alliance: {alliance}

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

    private val validTagIds: IntRange = {valid_tags}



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



        // Initial Start Pose

        follower.setPose(poseFactory.of({self.waypoints[0]['x']}, {self.waypoints[0]['y']}, {self.waypoints[0]['heading']}))



        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)

        intakeLauncher = IntakeLauncherSubsystem(robot)

        telemetrySubsystem = TelemetrySubsystem(telemetry)



        telemetry.addData("Status", "{opname} Initialized.")

        telemetry.update()

    }}



    override fun onInitLoop() {{

        aimingSubsystem.update(null)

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



        for idx, wp in enumerate(self.waypoints):

            act = wp["action"]

            x, y, h = wp["x"], wp["y"], wp["heading"]



            if idx > 0:

                code += f"""        // Step {idx+1}: Drive to ({x}, {y}) @ {h}°

        followPath(follower, Paths.line(follower.pose(), poseFactory.of({x}, {y}, {h})).constant(Math.toRadians({h}))),

"""



            if "Shoot" in act:

                code += f"""        // Action: {act}

        instant {{ currentStep = "Executing: {act}" }},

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

            currentStep = "Executing: {act}"

            robot.intake?.power = 1.0

            robot.intake2?.power = -1.0

        }},

        delay(2000L),

        instant {{ robot.intake?.power = 0.0; robot.intake2?.power = 0.0 }},

"""

            elif "Park" in act:

                code += f"""        // Action: {act}

        instant {{ currentStep = "Executing: {act}" }},

"""

            elif "Delay" in act:

                code += f"""        // Action: {act}

        delay(1000L),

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



    def export_json(self):

        import json

        plan = {

            "name": self.name_entry.get().strip() or "VisualCustomAutoOpMode",

            "alliance": self.alliance_var.get(),

            "waypoints": self.waypoints

        }

        self.code_text.delete(1.0, tk.END)

        self.code_text.insert(tk.END, json.dumps(plan, indent=2))



    def import_json(self):

        import json

        try:

            plan = json.loads(self.code_text.get(1.0, tk.END))

            if "name" in plan:

                self.name_entry.delete(0, tk.END)

                self.name_entry.insert(0, plan["name"])

            if "alliance" in plan:

                self.alliance_var.set(plan["alliance"])

            if "waypoints" in plan:

                self.waypoints = plan["waypoints"]

                self.selected_waypoint_idx = None

                self.update_listbox()

                self.redraw_field()

                self.generate_code()

        except json.JSONDecodeError:

            messagebox.showerror("Import Error", "Invalid JSON format in the output area.")




    def play_timelapse(self):
        import math
        if hasattr(self, 'is_animating') and self.is_animating:
            self.is_animating = False
            self.btn_animate.config(text="▶ Play Timelapse", bg="#059669")
            return

        if len(self.waypoints) < 2:
            messagebox.showinfo("Timelapse", "Need at least 2 waypoints to animate.")
            return

        self.is_animating = True
        self.btn_animate.config(text="■ Stop Timelapse", bg="#dc2626")
        self.anim_frames = []

        # Build frames
        for i in range(len(self.waypoints) - 1):
            w1 = self.waypoints[i]
            w2 = self.waypoints[i+1]

            dx = w2["x"] - w1["x"]
            dy = w2["y"] - w1["y"]
            dh = w2["heading"] - w1["heading"]
            # normalize angle
            dh = (dh + 180) % 360 - 180

            dist = math.hypot(dx, dy)
            steps = max(int(dist / 1.5), int(abs(dh) / 3.0), 10)

            for step in range(steps):
                t = step / float(steps)
                x = w1["x"] + dx * t
                y = w1["y"] + dy * t
                h = w1["heading"] + dh * t

                # Default arm to whatever action it has, handling basic state tracking
                arm_down = False
                w1_action = w1.get("action", "")
                w2_action = w2.get("action", "")
                if "Servo down" in w1_action or "Servo down" in w2_action:
                    arm_down = True
                if "Servo up" in w1_action or "Servo up" in w2_action:
                    arm_down = False

                self.anim_frames.append((x, y, h, arm_down, i+2, False, 0))

            # Pause at waypoint
            action = w2.get("action", "")
            arm_down = "Servo down" in action
            if "Servo up" in action:
                arm_down = False

            if "Shoot" in action or "feed" in action:
                # Add shooting animation frames (balls flying)
                for f in range(25):
                    self.anim_frames.append((w2["x"], w2["y"], w2["heading"], arm_down, i+2, True, f/25.0))
            else:
                for _ in range(15):
                    self.anim_frames.append((w2["x"], w2["y"], w2["heading"], arm_down, i+2, False, 0))
                
        self.current_anim_frame = 0
        self.anim_step()


    def draw_projectile(self, x, y, heading, distance, t):
        import math
        # Calculate position of the ball at time t (0.0 to 1.0)
        c = math.cos(math.radians(heading))
        s = math.sin(math.radians(heading))

        # Start at back of robot
        start_x = x - (16.875/2) * c
        start_y = y - (16.875/2) * s

        # End at distance
        end_x = start_x - distance * c
        end_y = start_y - distance * s

        # Current position
        curr_x = start_x + (end_x - start_x) * t
        curr_y = start_y + (end_y - start_y) * t

        cx, cy = self.field_to_canvas(curr_x, curr_y)
        self.canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="#ffff00", outline="#cc9900", width=2)

    def anim_step(self):

        if not hasattr(self, 'is_animating') or not self.is_animating or self.current_anim_frame >= len(self.anim_frames):
            self.is_animating = False
            self.btn_animate.config(text="▶ Play Timelapse", bg="#059669")
            self.redraw_field()
            return

        x, y, h, arm_down, wp_idx, is_shooting, shoot_progress = self.anim_frames[self.current_anim_frame]

        self.canvas.delete("all")
        for col in range(6):
            for row in range(6):
                x1, y1 = self.field_to_canvas(col * 24.0, (row + 1) * 24.0)
                x2, y2 = self.field_to_canvas((col + 1) * 24.0, row * 24.0)
                fill_color = "#2b2e38" if (col + row) % 2 == 0 else "#232630"
                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill_color, outline="#3e4354")
                t_num = row * 6 + col + 1
                self.canvas.create_text(x1 + 14, y1 + 12, text=f"T{t_num}", fill="#545b70", font=("Arial", 8))

        self.draw_static_field()

        if len(self.waypoints) > 1:
            pts = []
            for wp in self.waypoints:
                cx, cy = self.field_to_canvas(wp["x"], wp["y"])
                pts.extend([cx, cy])
            self.canvas.create_line(pts, fill="#00e676", width=2, dash=(4, 2))

        self.draw_robot(x, y, h, is_active=True, arm_down=arm_down)

        if is_shooting:
            for offset in [0, 0.2, 0.4, 0.6, 0.8]:
                p = (shoot_progress + offset) % 1.0
                if p > 0:
                    self.draw_projectile(x, y, h, 60.0, p)

        self.canvas.create_text(20, 20, text=f"TIMELAPSE: Moving to Waypoint {wp_idx}", fill="#00e676", font=("Arial", 14, "bold"), anchor="w")

        self.current_anim_frame += 1
        self.root.after(30, self.anim_step)

if __name__ == "__main__":

    root = tk.Tk()

    app = VisualAutoGeneratorGUI(root)

    root.mainloop()


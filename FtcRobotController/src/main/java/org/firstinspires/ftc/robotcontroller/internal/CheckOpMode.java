package org.firstinspires.ftc.robotcontroller.internal;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import java.lang.reflect.Method;
import java.lang.reflect.Field;
public class CheckOpMode {
    public static void check() {
        for (Field f : OpMode.class.getDeclaredFields()) {
            System.out.println("F: " + f.getName());
        }
        for (Method m : OpMode.class.getDeclaredMethods()) {
            System.out.println("M: " + m.getName());
        }
        OpMode m = null;
    }
}
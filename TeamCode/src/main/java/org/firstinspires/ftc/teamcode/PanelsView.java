package org.firstinspires.ftc.teamcode;

import java.lang.reflect.Constructor;
import java.lang.reflect.Method;

/**
 * Draws the robot, the auto's key points, and the turret aim on the Panels FIELD view.
 *
 * Why reflection: the Panels field API names could not be checked against the exact library
 * version here (fullpanels 1.0.19), and one wrong name would stop the whole app from building.
 * This looks the calls up at runtime instead. If anything does not match, drawing turns itself
 * OFF, the robot code keeps running normally, and {@link #status()} says what failed.
 *
 * Calls used (from the Pedro Quickstart's Drawing helper): PanelsField.INSTANCE.getField(),
 * the PEDRO_PATHING preset, FieldManager.setOffsets / setStyle / moveCursor / circle / line /
 * update, and a Style(fill, stroke, width).
 *
 * Open Panels in a browser at http://192.168.43.1:8001 and choose the Field tab.
 */
public final class PanelsView {
    private PanelsView() {}

    private static boolean tried = false;
    private static boolean ready = false;
    private static String error = "not started";

    private static Object field;
    private static Constructor<?> styleCtor;
    private static Method setStyle, moveCursor, circle, line, update;

    /** Call once from init(). Safe to call again. */
    public static void init() {
        if (tried) return;
        tried = true;
        try {
            Class<?> panelsField = Class.forName("com.bylazar.field.PanelsField");
            Object instance = panelsField.getField("INSTANCE").get(null);
            field = panelsField.getMethod("getField").invoke(instance);

            Object presets = panelsField.getMethod("getPresets").invoke(instance);
            Object pedroPreset = presets.getClass().getMethod("getPEDRO_PATHING").invoke(presets);
            find(field, "setOffsets", 1).invoke(field, pedroPreset);

            setStyle = find(field, "setStyle", 1);
            moveCursor = find(field, "moveCursor", 2);
            circle = find(field, "circle", 1);
            line = find(field, "line", 2);
            update = find(field, "update", 0);

            Class<?> styleClass = Class.forName("com.bylazar.field.Style");
            styleCtor = styleClass.getConstructor(String.class, String.class, double.class);
            ready = true;
            error = "";
        } catch (Throwable t) {
            ready = false;
            error = t.getClass().getSimpleName() + ": " + String.valueOf(t.getMessage());
        }
    }

    /** One line for the driver station: whether drawing works, or why it does not. */
    public static String status() {
        if (!tried) return "not started";
        return ready ? "drawing on Panels field" : "OFF (" + error + ")";
    }

    /** Draws one frame: robot + heading, turret aim line, and the marked points. */
    public static void draw(double x, double y, double headingRad, double aimWorldRad,
                            double[][] marks) {
        if (!ready) return;
        try {
            // Hive (field center) ring.
            style("", "#8E24AA", 1.5);
            circleAt(72.0, 72.0, 9.0);

            // Marked points: {x, y, kind}  kind 0 = start, 1 = pickup, 2 = park.
            for (double[] m : marks) {
                String color = m[2] == 0 ? "#2E7D32" : (m[2] == 1 ? "#EF6C00" : "#0277BD");
                style("", color, 1.5);
                circleAt(m[0], m[1], 4.0);
            }

            // Turret aim: line from the robot toward the hive.
            style("", "#E53935", 1.0);
            lineFromTo(x, y, x + 24.0 * Math.cos(aimWorldRad), y + 24.0 * Math.sin(aimWorldRad));

            // Robot body and heading.
            style("", "#3F51B5", 1.5);
            circleAt(x, y, 9.0);
            lineFromTo(x, y, x + 9.0 * Math.cos(headingRad), y + 9.0 * Math.sin(headingRad));

            update.invoke(field);
        } catch (Throwable t) {
            ready = false;
            error = "draw failed: " + t.getClass().getSimpleName();
        }
    }

    private static void style(String fill, String stroke, double width) throws Exception {
        setStyle.invoke(field, styleCtor.newInstance(fill, stroke, width));
    }

    private static void circleAt(double x, double y, double radius) throws Exception {
        moveCursor.invoke(field, x, y);
        circle.invoke(field, radius);
    }

    private static void lineFromTo(double x1, double y1, double x2, double y2) throws Exception {
        moveCursor.invoke(field, x1, y1);
        line.invoke(field, x2, y2);
    }

    /** Finds a public method by name and parameter count (so exact parameter types can differ). */
    private static Method find(Object target, String name, int params) throws NoSuchMethodException {
        for (Method m : target.getClass().getMethods()) {
            if (m.getName().equals(name) && m.getParameterCount() == params) return m;
        }
        throw new NoSuchMethodException(name + "/" + params);
    }
}

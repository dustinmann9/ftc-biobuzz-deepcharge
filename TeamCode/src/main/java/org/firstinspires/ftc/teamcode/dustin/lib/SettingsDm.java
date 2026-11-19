package org.firstinspires.ftc.teamcode.dustin.lib;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * The live-editable settings (public static fields of the @Configurable classes), read by name,
 * so a recording says which values were in use, and when a Panels edit changed one.
 */
public final class SettingsDm {

    private SettingsDm() {
    }

    /** "Class.FIELD" -> value as text, for every public static non-final field of each class. */
    public static Map<String, String> read(Class<?>... classes) {
        Map<String, String> values = new LinkedHashMap<>();
        for (Class<?> c : classes) {
            for (Field field : c.getFields()) {
                int mods = field.getModifiers();
                if (!Modifier.isStatic(mods) || Modifier.isFinal(mods)) {
                    continue;
                }
                try {
                    values.put(c.getSimpleName() + "." + field.getName(), text(field.get(null)));
                } catch (IllegalAccessException | RuntimeException ignored) {
                    // skip a field that can't be read
                }
            }
        }
        return values;
    }

    private static String text(Object value) {
        if (value instanceof double[]) {
            return Arrays.toString((double[]) value);
        }
        if (value instanceof int[]) {
            return Arrays.toString((int[]) value);
        }
        if (value instanceof Object[]) {
            return Arrays.toString((Object[]) value);
        }
        return String.valueOf(value);
    }
}

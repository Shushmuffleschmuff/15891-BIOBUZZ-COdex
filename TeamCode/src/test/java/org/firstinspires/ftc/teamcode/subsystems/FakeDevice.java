package org.firstinspires.ftc.teamcode.subsystems;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

/** Fake motor or servo that records every "set" call, for example "setPower 0.9". */
final class FakeDevice implements InvocationHandler {
    final List<String> writes = new ArrayList<>();
    double velocity;
    int velocityReads;
    int position;

    <T> T as(Class<T> type) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[] {type}, this));
    }

    @Override public Object invoke(Object proxy, Method method, Object[] args) {
        if (method.getName().startsWith("set")) {
            StringBuilder call = new StringBuilder(method.getName());
            for (Object arg : args) call.append(' ').append(arg);
            writes.add(call.toString());
        }
        if (method.getName().equals("getVelocity")) {
            velocityReads++;
            return velocity;
        }
        if (method.getName().equals("getCurrentPosition")) return position;
        Class<?> type = method.getReturnType();
        if (type == double.class) return 0.0;
        if (type == int.class) return 0;
        if (type == boolean.class) return false;
        return null;
    }

    int count(String method) {
        int count = 0;
        for (String write : writes) if (write.startsWith(method + " ")) count++;
        return count;
    }

    String last(String method) {
        String last = null;
        for (String write : writes) if (write.startsWith(method + " ")) last = write;
        return last;
    }
}

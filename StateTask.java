package org.firstinspires.ftc.teamcode.common.fsm;

import java.util.function.Consumer;

public class StateTask {
    private final Runnable onEnter;
    private final Consumer<Double> onUpdate;
    private final Runnable onExit;

    public StateTask(Runnable onEnter, Consumer<Double> onUpdate, Runnable onExit) {
        this.onEnter = onEnter;
        this.onUpdate = onUpdate;
        this.onExit = onExit;
    }

    public Runnable getOnEnter() { return onEnter; }
    public Consumer<Double> getOnUpdate() { return onUpdate; }
    public Runnable getOnExit() { return onExit; }

    public static StateTask create(Runnable onEnter, Consumer<Double> onUpdate, Runnable onExit) {
        return new StateTask(onEnter, onUpdate, onExit);
    }

    public static StateTask create(Runnable onEnter, Consumer<Double> onUpdate) {
        return new StateTask(onEnter, onUpdate, () -> {});
    }

    public static StateTask create(Runnable onEnter, Runnable onExit) {
        return new StateTask(onEnter, dt -> {}, onExit);
    }

    public static StateTask create(Runnable onEnter) {
        return new StateTask(onEnter, dt -> {}, () -> {});
    }

    public static StateTask create(Consumer<Double> onUpdate) {
        return new StateTask(() -> {}, onUpdate, () -> {});
    }

    public static StateTask empty() {
        return new StateTask(() -> {}, dt -> {}, () -> {});
    }
}

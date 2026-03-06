package org.firstinspires.ftc.teamcode.common.fsm;

import java.util.*;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

public class StateSequence {
    public static class Step {
        final StateTask task;
        final double minTime;
        final BooleanSupplier condition;

        Step(StateTask task, BooleanSupplier condition, double minTime) {
            this.task = task;
            this.condition = condition;
            this.minTime = minTime;
        }
    }

    private final List<Step> steps = new ArrayList<>();
    private int currentStep = 0;
    private long stepEnterTime;

    public StateSequence step(StateTask task, BooleanSupplier condition, double minTime) {
        if (task == null) throw new IllegalArgumentException("StateTask cannot be null");
        steps.add(new Step(task, condition, minTime));
        return this;
    }

    public StateSequence step(StateTask task, BooleanSupplier condition) {
        return step(task, condition, 0.0);
    }

    public StateSequence step(StateTask task, double minTime) {
        return step(task, () -> true, minTime);
    }

    public StateSequence step(StateTask task) {
        return step(task, () -> true, 0.0);
    }

    public void reset(long now) {
        if (currentStep < steps.size()) {
            Runnable onExit = steps.get(currentStep).task.getOnExit();
            if (onExit != null) onExit.run();
        }

        currentStep = 0;
        stepEnterTime = now;
    }

    void start(long now) {
        if (!steps.isEmpty()) {
            stepEnterTime = now;
            Runnable onEnter = steps.get(0).task.getOnEnter();
            if (onEnter != null) onEnter.run();
        }
    }

    boolean update(double dt, long now) {
        if (currentStep >= steps.size()) return true;

        Step step = steps.get(currentStep);
        Consumer<Double> onUpdate = step.task.getOnUpdate();
        if (onUpdate != null) onUpdate.accept(dt);

        double timeInStep = (now - stepEnterTime) / 1e9;
        if (timeInStep >= step.minTime && step.condition.getAsBoolean()) {
            Runnable onExit = step.task.getOnExit();
            if (onExit != null) onExit.run();

            currentStep++;

            if (currentStep < steps.size()) {
                stepEnterTime = now;
                Runnable nextOnEnter = steps.get(currentStep).task.getOnEnter();
                if (nextOnEnter != null) nextOnEnter.run();
            }
        }

        return currentStep >= steps.size();
    }
}

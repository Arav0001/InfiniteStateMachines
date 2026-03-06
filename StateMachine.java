package org.firstinspires.ftc.teamcode.common.fsm;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.*;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;

public class StateMachine<E extends Enum<E>> {
    public class Transition {
        final BooleanSupplier condition;
        final E nextStateE;
        final double minTime;
        final boolean onComplete;
        final E fromStateE;

        Transition(BooleanSupplier condition, E nextStateE, double minTime, boolean onComplete, E fromStateE) {
            this.condition = condition;
            this.nextStateE = nextStateE;
            this.minTime = minTime;
            this.onComplete = onComplete;
            this.fromStateE = fromStateE;
        }

        Transition(BooleanSupplier condition, E nextStateE, double minTime, boolean onComplete) {
            this(condition, nextStateE, minTime, onComplete, null);
        }

        Transition(BooleanSupplier condition, E nextStateE, double minTime) {
            this(condition, nextStateE, minTime, false);
        }

        boolean canFireFrom(E previousStateE) {
            return fromStateE == null || fromStateE == previousStateE;
        }
    }

    public class State {
        final E stateE;
        Runnable onEnter;
        Consumer<Double> onUpdate;
        Runnable onExit;
        final List<Transition> transitions = new ArrayList<>();
        boolean isSequence = false;
        boolean isVolatileSequence = false;
        boolean sequenceComplete = false;
        StateSequence sequence = null;

        State(E stateE, Runnable onEnter, Consumer<Double> onUpdate, Runnable onExit) {
            this.stateE = stateE;
            this.onEnter = onEnter;
            this.onUpdate = onUpdate;
            this.onExit = onExit;
        }

        void enter() {
            if (onEnter != null) onEnter.run();
        }

        void update(double dt) {
            if (onUpdate != null) onUpdate.accept(dt);
        }

        void exit() {
            if (onExit != null) onExit.run();
        }
    }

    private final Map<E, State> states = new HashMap<>();
    private State currentState;
    private State previousState;
    private State lastDefinedState;
    private final ElapsedTime timer = new ElapsedTime();
    private long lastUpdateTime;
    private long stateEnterTime;
    private E initialStateE;
    private boolean hasStarted = false;
    private final Deque<E> stateHistory = new ArrayDeque<>();

    public StateMachine() {
        timer.reset();
        this.lastUpdateTime = getTime();
    }

    public StateMachine<E> state(E stateE, Runnable onEnter, Consumer<Double> onUpdate, Runnable onExit) {
        State state = new State(stateE, onEnter, onUpdate, onExit);
        states.put(stateE, state);
        lastDefinedState = state;
        return this;
    }

    public StateMachine<E> state(E stateE, StateTask task) {
        return state(stateE, task.getOnEnter(), task.getOnUpdate(), task.getOnExit());
    }

    public StateMachine<E> parallelState(E stateE, StateTask... tasks) {
        return state(stateE,
                () -> {
                    for (StateTask t : tasks) {
                        Runnable onEnter = t.getOnEnter();
                        if (onEnter != null) onEnter.run();
                    }
                },
                dt -> {
                    for (StateTask t : tasks) {
                        Consumer<Double> onUpdate = t.getOnUpdate();
                        if (onUpdate != null) onUpdate.accept(dt);
                    }
                },
                () -> {
                    for (StateTask t : tasks) {
                        Runnable onExit = t.getOnExit();
                        if (onExit != null) onExit.run();
                    }
                }
        );
    }

    public StateMachine<E> path(E stateE, Follower follower, Path path, E nextStateE) {
        return this
            .state(stateE, () -> follower.followPath(path, false), dt -> {}, () -> {})
                .transition(() -> !follower.isBusy(), nextStateE);
    }

    public StateMachine<E> pathWithTask(E stateE, Follower follower, Path path, E nextStateE, StateTask task) {
        return this
            .state(stateE, () -> {
                    follower.followPath(path, false);
                    task.getOnEnter().run();
                }, dt -> task.getOnUpdate().accept(dt), () -> task.getOnExit().run())
                .transition(() -> !follower.isBusy(), nextStateE);
    }

    public StateMachine<E> pathWithTask(E stateE, Follower follower, Path path, E nextStateE, StateTask task, Double minTime) {
        return this
                .state(stateE, () -> {
                    follower.followPath(path, false);
                    task.getOnEnter().run();
                }, dt -> task.getOnUpdate().accept(dt), () -> task.getOnExit().run())
                .transition(() -> !follower.isBusy(), nextStateE, minTime);
    }

    public StateMachine<E> holdingPath(E stateE, Follower follower, Path path, E nextStateE) {
        return this
            .state(stateE, () -> follower.followPath(path, true), dt -> {}, () -> {})
                .transition(() -> !follower.isBusy(), nextStateE);
    }

    public StateMachine<E> path(E stateE, Follower follower, PathChain pathChain, E nextStateE) {
        return this
            .state(stateE, () -> follower.followPath(pathChain, false), dt -> {}, () -> {})
                .transition(() -> !follower.isBusy(), nextStateE);
    }

    public StateMachine<E> pathWithTask(E stateE, Follower follower, PathChain pathChain, E nextStateE, StateTask task) {
        return this
                .state(stateE, () -> {
                    follower.followPath(pathChain, false);
                    task.getOnEnter().run();
                }, dt -> task.getOnUpdate().accept(dt), () -> task.getOnExit().run())
                .transition(() -> !follower.isBusy(), nextStateE);
    }

    public StateMachine<E> pathWithTask(E stateE, Follower follower, PathChain pathChain, E nextStateE, StateTask task, Double minTime) {
        return this
                .state(stateE, () -> {
                    follower.followPath(pathChain, false);
                    task.getOnEnter().run();
                }, dt -> task.getOnUpdate().accept(dt), () -> task.getOnExit().run())
                .transition(() -> !follower.isBusy(), nextStateE, minTime);
    }

    public StateMachine<E> holdingPath(E stateE, Follower follower, PathChain pathChain, E nextStateE) {
        return this
            .state(stateE, () -> follower.followPath(pathChain, true), dt -> {}, () -> {})
                .transition(() -> !follower.isBusy(), nextStateE);
    }

    private State sequence(E stateE, StateSequence sequence, boolean volatileMode) {
        State state = new State(stateE, null, null, null);

        state.onEnter = () -> {
            sequence.reset(getTime());
            sequence.start(getTime());
            state.sequenceComplete = false;
        };

        state.onUpdate = dt -> {
            state.sequenceComplete = sequence.update(dt, getTime());

            if (volatileMode && !state.sequenceComplete) {
                for (Transition t : state.transitions) {
                    E prevStateE = previousState != null ? previousState.stateE : null;
                    if (!t.onComplete && t.canFireFrom(prevStateE) && timeInState() >= t.minTime && t.condition.getAsBoolean()) {
                        if (states.containsKey(t.nextStateE)) {
                            transitionTo(t.nextStateE);
                            return;
                        }
                    }
                }
            }
        };

        state.onExit = () -> sequence.reset(getTime());

        state.isSequence = true;
        state.isVolatileSequence = volatileMode;
        state.sequence = sequence;
        return state;
    }

    public StateMachine<E> blockingSequence(E stateE, StateSequence sequence) {
        State state = sequence(stateE, sequence, false);
        states.put(stateE, state);
        lastDefinedState = state;
        return this;
    }

    public StateMachine<E> volatileSequence(E stateE, StateSequence sequence) {
        State state = sequence(stateE, sequence, true);
        states.put(stateE, state);
        lastDefinedState = state;
        return this;
    }

    public StateMachine<E> transition(BooleanSupplier condition, E stateToE, double minTime) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(condition, stateToE, minTime));
        return this;
    }

    public StateMachine<E> transition(BooleanSupplier condition, E stateToE) {
        return transition(condition, stateToE, 0.0);
    }

    public StateMachine<E> transitionFrom(E fromStateE, BooleanSupplier condition, E toStateE, double minTime) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(condition, toStateE, minTime, false, fromStateE));
        return this;
    }

    public StateMachine<E> transitionFrom(E fromStateE, E toStateE, double minTime) {
        return transitionFrom(fromStateE, () -> true, toStateE, minTime);
    }

    public StateMachine<E> transitionFrom(E fromStateE, E toStateE) {
        return transitionFrom(fromStateE, () -> true, toStateE, 0.0);
    }

    public StateMachine<E> timeout(double time, E stateToE) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(() -> true, stateToE, time));
        return this;
    }

    public StateMachine<E> binaryTransition(BooleanSupplier condition, E stateToIfTrueE, double minTimeIfTrue, E stateToIfFalseE, double minTimeIfFalse) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(condition, stateToIfTrueE, minTimeIfTrue));
        lastDefinedState.transitions.add(new Transition(() -> !condition.getAsBoolean(), stateToIfFalseE, minTimeIfFalse));
        return this;
    }

    public StateMachine<E> binaryTransition(BooleanSupplier condition, E stateToIfTrueE, E stateToIfFalseE) {
        return binaryTransition(condition, stateToIfTrueE, 0.0, stateToIfFalseE, 0.0);
    }

    public StateMachine<E> onComplete(E stateToE) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(() -> true, stateToE, 0.0, true));
        return this;
    }

    public StateMachine<E> onCompleteFrom(E fromStateE, E stateToE) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(() -> true, stateToE, 0.0, true, fromStateE));
        return this;
    }

    public StateMachine<E> onCompleteFrom(E fromStateE, E stateToE, Double minTime) {
        if (lastDefinedState == null) throw new IllegalStateException("No state defined before adding a transition");

        lastDefinedState.transitions.add(new Transition(() -> true, stateToE, minTime, true, fromStateE));
        return this;
    }

    public StateMachine<E> delay(double time, E stateToE) {
        return transition(() -> true, stateToE, time);
    }

    public void setInitial(E stateE) {
        if (!states.containsKey(stateE)) throw new IllegalArgumentException("Cannot set initial state to " + stateE + " because it has not been defined.");
        this.initialStateE = stateE;
    }

    public E getCurrentState() {
        return currentState != null ? currentState.stateE : null;
    }

    public E getPreviousState() {
        return previousState != null ? previousState.stateE : null;
    }

    public List<E> getHistory() {
        return new ArrayList<>(stateHistory);
    }

    public double timeInState() {
        return (getTime() - stateEnterTime) / 1e9;
    }

    public void update() {
        long now = getTime();

        if (!hasStarted) {
            if (initialStateE == null) throw new IllegalStateException("State machine cannot be updated before an initial state is set with setInitial()");

            currentState = states.get(initialStateE);
            stateEnterTime = now;
            stateHistory.addLast(initialStateE);
            assert currentState != null;
            currentState.enter();
            hasStarted = true;
        }

        double dt = (now - lastUpdateTime) / 1e9;
        lastUpdateTime = now;

        if (currentState == null) return;

        currentState.update(dt);

        if (currentState.isVolatileSequence) return;

        E prevStateE = previousState != null ? previousState.stateE : null;

        for (Transition t : currentState.transitions) {
            boolean shouldTransition = false;

            if (!t.canFireFrom(prevStateE)) continue;

            if (currentState.isSequence && t.onComplete) {
                shouldTransition = currentState.sequenceComplete && timeInState() >= t.minTime && t.condition.getAsBoolean();
            } else if (!t.onComplete) {
                shouldTransition = timeInState() >= t.minTime && t.condition.getAsBoolean();
            }

            if (shouldTransition && states.containsKey(t.nextStateE)) {
                transitionTo(t.nextStateE);
                break;
            }
        }
    }

    private void transitionTo(E nextStateE) {
        currentState.exit();

        previousState = currentState;

        currentState = states.get(nextStateE);
        stateEnterTime = getTime();

        stateHistory.addLast(nextStateE);

        assert currentState != null;
        currentState.enter();
    }

    public void forceTransition(E stateToE) {
        if (!states.containsKey(stateToE)) throw new IllegalArgumentException("Cannot force transition to undefined state: " + stateToE);

        transitionTo(stateToE);
    }

    public boolean hasState(E stateE) {
        return states.containsKey(stateE);
    }

    public boolean hasTransition(E stateFromE, E stateToE) {
        State state = states.get(stateFromE);
        if (state == null) return false;
        return state.transitions.stream().anyMatch(t -> t.nextStateE == stateToE);
    }

    private long getTime() {
        return timer.nanoseconds();
    }
}

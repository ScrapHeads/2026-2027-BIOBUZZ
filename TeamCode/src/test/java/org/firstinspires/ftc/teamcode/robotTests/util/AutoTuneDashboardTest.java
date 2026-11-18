package org.firstinspires.ftc.teamcode.robotTests.util;

import static org.junit.jupiter.api.Assertions.*;
import static org.firstinspires.ftc.teamcode.config.FlywheelTurretAutoTuneConfig.*;

import com.acmerobotics.dashboard.config.ConstantProvider;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.dashboard.config.variable.BasicVariable;
import com.acmerobotics.dashboard.config.variable.ConfigVariable;
import com.acmerobotics.dashboard.config.variable.ConfigVariableDeserializer;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.acmerobotics.dashboard.config.variable.VariableType;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;

import org.firstinspires.ftc.teamcode.config.FlywheelTurretAutoTuneConfig;
import org.firstinspires.ftc.teamcode.util.tuning.AutoTuneCommandGate;
import org.firstinspires.ftc.teamcode.util.tuning.FlywheelTurretTuning;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Exercises the actual Dashboard numeric JSON/reflection adapters without starting Android hardware. */
class AutoTuneDashboardTest {
    private final FlywheelTurretTuning originalResult = RESULT.copy();

    @BeforeEach
    void resetCommand() { REQUEST = 0; }

    @AfterEach
    void restoreConfig() {
        RESULT.copyFrom(originalResult);
        REQUEST = 0;
    }

    @Test
    void savedNumericRequestRunsOnceAndRemainsVisibleAcrossRepeatedPolls() {
        CustomVariable config = ReflectionConfig.createVariableFromClass(FlywheelTurretAutoTuneConfig.class);
        ConfigVariable<?> request = config.getVariable("REQUEST");
        assertEquals(VariableType.INT, request.getType());
        assertNull(config.getVariable("EXECUTE"));
        Gson gson = new GsonBuilder().registerTypeHierarchyAdapter(
                ConfigVariable.class, new ConfigVariableDeserializer()).create();
        ConfigVariable<?> saved = gson.fromJson(
                "{\"__type\":\"int\",\"__value\":3}", ConfigVariable.class);
        updateVariable(request, saved);
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        assertEquals(Action.TUNE_FLYWHEEL, gate.poll(false, false, false));
        for (int i = 0; i < 100; i++) {
            assertEquals(Action.NONE, gate.poll(false, false, false));
            assertEquals(3, REQUEST);
            assertEquals(3, request.getValue());
        }
    }

    @Test
    void allDocumentedCodesMapToTheIntendedAction() {
        Action[] expected = {Action.NONE, Action.RUN_ALL, Action.TUNE_TURRET,
                Action.TUNE_FLYWHEEL, Action.TUNE_COMPENSATION, Action.VERIFY,
                Action.TEST, Action.APPLY, Action.SAVE, Action.LOAD, Action.STOP};
        for (int code = 0; code < expected.length; code++) {
            assertEquals(expected[code], Action.fromRequest(code));
            assertEquals(code, expected[code].requestCode);
        }
    }

    @Test
    void zeroThenDesiredNumberRearmsTheSameCommand() {
        CustomVariable config = ReflectionConfig.createVariableFromClass(FlywheelTurretAutoTuneConfig.class);
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        set(config.getVariable("REQUEST"), 1);
        assertEquals(Action.RUN_ALL, gate.poll(false, false, false));
        assertEquals(Action.NONE, gate.poll(false, false, false));
        set(config.getVariable("REQUEST"), 0);
        assertEquals(Action.NONE, gate.poll(false, false, false));
        set(config.getVariable("REQUEST"), 1);
        assertEquals(Action.RUN_ALL, gate.poll(false, false, false));
    }

    @Test
    void requestsAndAPressesDuringBusyActionCannotQueueLaterMotion() {
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        gate.synchronize(false);
        REQUEST = 6;
        assertEquals(Action.NONE, gate.poll(true, false, true));
        assertEquals(6, REQUEST);
        assertEquals(Action.NONE, gate.poll(true, false, false));
    }

    @Test
    void stopNumberAndGamepadBHavePriorityEvenWhileBusy() {
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        REQUEST = 10;
        assertEquals(Action.STOP, gate.poll(true, false, true));
        assertEquals(10, REQUEST);
        REQUEST = 1;
        assertEquals(Action.STOP, gate.poll(true, true, true));
        assertEquals(1, REQUEST);
        assertEquals(Action.NONE, gate.poll(true, false, false));
    }

    @Test
    void invalidNumbersReportInvalidWithoutChangingTheDashboardValue() {
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        for (int code : new int[]{-1, -20, 11, Integer.MAX_VALUE}) {
            REQUEST = code;
            assertEquals(Action.INVALID, gate.poll(false, false, false));
            assertEquals(code, REQUEST);
            assertEquals(Action.NONE, gate.poll(false, false, false));
        }
    }

    @Test
    void directGamepadAStartsRunAllWithoutAnyDashboardWrite() {
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        gate.synchronize(false);
        assertEquals(Action.RUN_ALL, gate.poll(true, false, false));
        assertEquals(0, REQUEST);
        assertEquals(Action.NONE, gate.poll(true, false, false));
        gate.poll(false, false, false);
        assertEquals(Action.RUN_ALL, gate.poll(true, false, false));
    }

    @Test
    void preStartValuesAndHeldARequireANewUserActionAfterStart() {
        AutoTuneCommandGate gate = new AutoTuneCommandGate();
        REQUEST = 1;
        gate.synchronize(true);
        assertEquals(1, REQUEST);
        assertEquals(Action.NONE, gate.poll(true, false, false));
        gate.poll(false, false, false);
        assertEquals(Action.RUN_ALL, gate.poll(true, false, false));
    }

    @Test
    void dashboardStillReadsAndEditsResultAfterInitLoadAndPublishingStages() {
        CustomVariable config = ReflectionConfig.createVariableFromClass(FlywheelTurretAutoTuneConfig.class);
        CustomVariable fields = (CustomVariable) config.getVariable("RESULT");
        FlywheelTurretTuning boundObject = RESULT;
        for (double gain : new double[]{0.0004, 0.0006, 0.0008}) {
            FlywheelTurretTuning proposal = RESULT.copy();
            proposal.flywheelF = gain;
            RESULT.copyFrom(proposal);
            assertSame(boundObject, RESULT);
            assertEquals(gain, fields.getVariable("flywheelF").getValue());
        }
        set(fields.getVariable("holdingPower"), -0.12);
        assertEquals(-0.12, RESULT.holdingPower);
        assertEquals(-0.12, RESULT.copy().holdingPower);
    }

    @SuppressWarnings("unchecked")
    private static <T> void set(ConfigVariable<?> variable, T value) {
        ((ConfigVariable<T>) variable).update(new BasicVariable<>(new ConstantProvider<>(value)));
    }

    @SuppressWarnings({"rawtypes", "unchecked"})
    private static void updateVariable(ConfigVariable variable, ConfigVariable value) {
        variable.update(value);
    }
}

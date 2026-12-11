package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Collections;
import java.util.EnumSet;
import java.util.List;
import java.util.OptionalDouble;

/** Reads BIOBUZZ HIVE AprilTags from the configured Limelight fiducial pipeline. */
public class BioBuzzCamera {
    private static final long MAX_RESULT_AGE_MS = 250;

    /** The four CELL tag clusters in Competition Manual section 9.9. */
    public enum HiveCell {
        RED_SCORING(30, 33),
        RED_AUDIENCE(34, 37),
        BLUE_AUDIENCE(38, 41),
        BLUE_SCORING(42, 45);

        private final int firstTagId;
        private final int lastTagId;

        HiveCell(int firstTagId, int lastTagId) {
            this.firstTagId = firstTagId;
            this.lastTagId = lastTagId;
        }

        private boolean containsTag(int tagId) {
            return tagId >= firstTagId && tagId <= lastTagId;
        }
    }

    private final Limelight3A limelight;
    private final LinearOpMode mode;

    public BioBuzzCamera(HardwareMap hardwareMap, LinearOpMode mode) {
        this.mode = mode;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
    }

    /** Returns the first visible HIVE tag ID, or 0 if none is visible. */
    public int detectTagID() {
        for (LLResultTypes.FiducialResult tag : getFreshFiducials()) {
            int tagId = tag.getFiducialId();
            if (tagId >= HiveCell.RED_SCORING.firstTagId && tagId <= HiveCell.BLUE_SCORING.lastTagId) {
                return tagId;
            }
        }
        return 0;
    }

    /** Returns the CELL clusters visible in the latest valid frame. */
    public EnumSet<HiveCell> getVisibleHiveCells() {
        EnumSet<HiveCell> cells = EnumSet.noneOf(HiveCell.class);
        HiveCell[] allCells = HiveCell.values();
        for (LLResultTypes.FiducialResult tag : getFreshFiducials()) {
            int tagId = tag.getFiducialId();
            for (HiveCell cell : allCells) {
                if (cell.containsTag(tagId)) {
                    cells.add(cell);
                    break;
                }
            }
        }
        return cells;
    }

    /** Returns the specified tag's horizontal angle in degrees, if visible. */
    public OptionalDouble findTx(int targetTagId) {
        for (LLResultTypes.FiducialResult tag : getFreshFiducials()) {
            if (tag.getFiducialId() == targetTagId) {
                return OptionalDouble.of(tag.getTargetXDegrees());
            }
        }
        return OptionalDouble.empty();
    }

    /** Returns the tag's horizontal angle in degrees, or 0.0 if it is missing. */
    public double getTx(int targetTagId) {
        OptionalDouble tx = findTx(targetTagId);
        if (tx.isPresent() && mode != null) {
            mode.telemetry.addData("Limelight tag", "%d: tx %.3f deg", targetTagId, tx.getAsDouble());
        }
        return tx.orElse(0.0);
    }

    private List<LLResultTypes.FiducialResult> getFreshFiducials() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_RESULT_AGE_MS) {
            return Collections.emptyList();
        }
        return result.getFiducialResults();
    }
}

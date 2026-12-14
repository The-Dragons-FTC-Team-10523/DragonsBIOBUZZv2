package org.firstinspires.ftc.teamcode.Subsystems;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Utilities.alliance;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * LimelightIntakeHelper
 * Subsystem helper for retrieving Limelight 3A vision detections (Detector,
 * Classifier, or standard pipeline), calculating target distance, and
 * computing driving commands to approach and intake targets.
 */
public class Cameras {
    //Limelight Variables

    private Limelight3A limelight;
    private boolean initializedSuccessfully = false;

    // Physical mounting configuration (in inches and degrees)
    private double cameraHeightInches = 8.0;   // Lens center height above ground
    private double cameraPitchDegrees = 15.0;  // Upward (+)/downward (-) pitch angle relative to horizontal
    private double targetHeightInches = 1.5;   // Target ball center height above ground

    // Control gains for tracking
    private double kpTurn = 0.035;     // Proportional gain for steering towards target tx
    private double kpDrive = 0.05;     // Proportional gain for forward drive
    private double minDrivePower = 0.15; // Minimum drive power to overcome mechanical friction
    //Webcam variables
    public AprilTagProcessor cam;
    public VisionPortal visionPortal;

    Turret turret;
    public alliance alliance;
    public boolean camInitialized;
    double pollenCurrentPosition;
    List<AprilTagDetection> currentDetections = new ArrayList<>();
    List<AprilTagDetection> lastDetections = new ArrayList<>();

    public static class TargetData { //yo is that more limelight variables
        public boolean hasTarget = false;
        public String className = "None";
        public double tx = 0.0;           // Horizontal angle error (degrees)
        public double ty = 0.0;           // Vertical angle error (degrees)
        public double area = 0.0;         // Target area (% of image)
        public double confidence = 0.0;   // Neural Network detection confidence
        public double distanceInches = 0.0; // Estimated ground distance
        public double turnPower = 0.0;    // Drivetrain turn power
        public double drivePower = 0.0;   // Drivetrain forward drive power
        public double strafePower = 0.0;  // Drivetrain strafe power
        
        // Diagnostic info
        public boolean resultValid = false;
        public int detectorCount = 0;
        public int classifierCount = 0;
        public int pipelineIndex = 0;
        public String statusText = "";
    }

    public Cameras(HardwareMap hardwareMap, String limelightHardwareName) {
        try {
            limelight = hardwareMap.get(Limelight3A.class, limelightHardwareName);
            limelight.pipelineSwitch(0);
            limelight.start();
            initializedSuccessfully = true;
        } catch (Exception e) {
            initializedSuccessfully = false;
        }
        // WEBCAM STUFFFFFFFF
        turret = new Turret(hardwareMap);
        this.alliance = alliance;
        // Initialize  Camerax
        try {
            cam = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setDrawTagID(true)
                    .setDrawAxes(true)
                    .setDrawTagOutline(true)
                    .build();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "cam"))
                    .addProcessor(cam)
                    .setCameraResolution(new Size(1280, 800))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(true)
                    .build();
            camInitialized = true;
        } catch (Exception e) {
            camInitialized = false;
        }
    }
//Limelight Functions
    public void setPipeline(int index) {
        if (limelight != null) {
            limelight.pipelineSwitch(index);
        }
    }

    public void setCameraMounting(double heightInches, double pitchDegrees, double targetHeightInches) {
        this.cameraHeightInches = heightInches;
        this.cameraPitchDegrees = pitchDegrees;
        this.targetHeightInches = targetHeightInches;
    }

    public void setGains(double kpTurn, double kpDrive, double minDrivePower) {
        this.kpTurn = kpTurn;
        this.kpDrive = kpDrive;
        this.minDrivePower = minDrivePower;
    }


    public boolean isInitialized() {
        return initializedSuccessfully;
    }

    public Limelight3A getLimelight() {
        return limelight;
    }

    public void limelightStop() {
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {}
        }
    }
    // Webcam functions!!
    public List<AprilTagDetection> webcamGetDetections() {
        if (camInitialized && cam != null) {
            return cam.getDetections();
        }
        return new ArrayList<>();
    }
    public AprilTagClusterDetection webcamGetPrimaryClusterDetection() {
        List<AprilTagDetection> detections = webcamGetDetections();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                if (clusterDet.ftcPose != null) {
                    return clusterDet;
                }
            }
        }
        return null;
    }
    public AprilTagClusterDetection webcamGetClusterDetection(String clusterName) {
        List<AprilTagDetection> detections = webcamGetDetections();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                if (clusterDet.metadata != null && clusterDet.ftcPose != null) {
                    if (clusterName == null || clusterName.isEmpty() || clusterName.equalsIgnoreCase(clusterDet.metadata.name) || clusterName.equalsIgnoreCase(clusterDet.metadata.shortName)) {
                        return clusterDet;
                    }
                }
            }
        }
        return null;
    }
    public void webcamTelemetry(Telemetry telemetry) {
        currentDetections = webcamGetDetections();
        if (!currentDetections.isEmpty()) {
            lastDetections = currentDetections;
        }

        telemetry.addLine("---Camera---");
        if (lastDetections.isEmpty()) {
            telemetry.addLine("No detections yet");
        } else {
            for (AprilTagDetection detection : lastDetections) {
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null) {
                        telemetry.addLine("Cluster Detected:" + clusterDet.metadata.name + " " + clusterDet.percentClusterFound + "%");
                        if (clusterDet.ftcPose != null) {
                            telemetry.addLine("XYZ:" + String.format("%.2f", clusterDet.ftcPose.x) + " " + String.format("%.2f", clusterDet.ftcPose.y) + " " + String.format("%.2f", clusterDet.ftcPose.z));
                            telemetry.addLine("PRY:" + String.format("%.2f", clusterDet.ftcPose.pitch) + " " + String.format("%.2f", clusterDet.ftcPose.roll) + " " + String.format("%.2f", clusterDet.ftcPose.yaw));
                            telemetry.addLine("RBE:" + String.format("%.2f", clusterDet.ftcPose.range) + " " + String.format("%.2f", clusterDet.ftcPose.bearing) + " " + String.format("%.2f", clusterDet.ftcPose.elevation));
                        }
                    }
                }
            }
        }
        telemetry.update();
    }

    public void webcamStop() {
        if (visionPortal != null) {
            try {
                visionPortal.close();
            } catch (Exception ignored) {}
        }
    }
}

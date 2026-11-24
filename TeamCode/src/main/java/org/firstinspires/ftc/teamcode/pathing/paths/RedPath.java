package org.firstinspires.ftc.teamcode.pathing.paths;

// schemaVersion=4
// className=RedPath
// library=pedro
// format=posefactory
// headingWrapHalf=false
// presetId=pedro-biobuzz
// presetField=ReferenceImages/biobuzzPedropathing.webp
// measurementUnit=in
// fieldSize=144
// fieldWidth=144
// fieldHeight=144
// origin=bottomLeft
// coordinateSystem=pedro
// robotLen=17.5
// robotWid=16
// dataMeasurementUnit=in
// dataOrigin=bottomLeft
// dataCoordinateSystem=pedro
// graph=[{"id":"segment1","anchorIds":["a1","a2"],"finished":false},{"id":"s1","anchorIds":["a3","a4"],"finished":false},{"id":"s2","anchorIds":["a3","a5"],"finished":false},{"id":"s3","anchorIds":["a4","a9","a10"],"finished":false},{"id":"s4","anchorIds":["a11","a12"],"finished":false},{"id":"s5","anchorIds":["a11","a13"],"finished":true},{"id":"s6","anchorIds":["a10","a11"],"finished":false},{"id":"s7","anchorIds":["a2","a3"],"finished":false},{"id":"s8","anchorIds":["a5","a6","a4"],"finished":false},{"id":"s10","anchorIds":["a12","a7"],"finished":false}]
// graphEditor={"activeSection":"s6","choices":{"a1":"segment1","in-a3":"s7","a3":"s2","in-a5":"s2","in-a4":"s8","main-out-a4":"s3","a4":"s3","in-a9":"s3","main-out-a11":"s4","in-a11":"s6","a11":"s4","in-a13":"s5","in-a10":"s3","a10":"s6","in-a12":"s4","in-a2":"segment1","a2":"s7","in-a7":"s10","a7":"s9","a12":"s10","a5":"s8"},"compare":false}
import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public final class RedPath {
    // plannerSegment={"name":"StartToLaunch","color":"#38bdf8","method":"startToLaunch"}
    private final PoseFactory startToLaunchPoses = PoseFactory.degrees();
    public final Pose startToLaunchPoint1 = startToLaunchPoses.of(58.186719106, 9.046529313, 90.000000000); // role=anchor anchor=0 locked=false
    public final Pose startToLaunchPoint2 = startToLaunchPoses.of(42.323725563, 18.671266968, 60.000000000); // role=anchor anchor=1 locked=false
    
    public Path startToLaunch() {
        return Paths.line(startToLaunchPoint1, startToLaunchPoint2).linear(startToLaunchPoint1, startToLaunchPoint2);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"GoToFlower","color":"#38bdf8","method":"goToFlower"}
    private final PoseFactory goToFlowerPoses = PoseFactory.degrees();
    public final Pose goToFlowerPoint1 = goToFlowerPoses.of(28.421326728, 26.157174033, 50.000000000); // role=anchor anchor=0 locked=false
    public final Pose goToFlowerPoint2 = goToFlowerPoses.of(14.518927893, 52.536084643, 180.000000000); // role=anchor anchor=1 locked=false
    
    public Path goToFlower() {
        return Paths.line(goToFlowerPoint1, goToFlowerPoint2).linear(goToFlowerPoint1, goToFlowerPoint2);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"NoTipGardenPickUp","color":"#a78bfa","method":"noTipGardenPickUp"}
    private final PoseFactory noTipGardenPickUpPoses = PoseFactory.degrees();
    public final Pose noTipGardenPickUpPoint2 = noTipGardenPickUpPoses.of(9.171851417, 9.403001078, 270.000000000); // role=anchor anchor=1 locked=false
    private final Pose noTipGardenPickUpControl2_1 = noTipGardenPickUpPoses.of(10.419502595, 27.939532858, 0.000000000); // role=control anchor=1 control=0 locked=false
    
    public Path noTipGardenPickUp() {
        return Paths.curve(goToFlowerPoint1, noTipGardenPickUpControl2_1, noTipGardenPickUpPoint2).linear(goToFlowerPoint1, noTipGardenPickUpPoint2);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"PickUpFromLeftFlower","color":"#d01f0b","method":"pickUpFromLeftFlower"}
    private final PoseFactory pickUpFromLeftFlowerPoses = PoseFactory.degrees();
    public final Pose pickUpFromLeftFlowerPoint2 = pickUpFromLeftFlowerPoses.of(34.659582616, 87.470317614, 90.000000000); // role=anchor anchor=1 locked=false
    private final Pose pickUpFromLeftFlowerControl2_1 = pickUpFromLeftFlowerPoses.of(35.372526146, 64.477888771, 0.000000000); // role=control anchor=1 control=0 locked=false
    public final Pose pickUpFromLeftFlowerPoint3 = pickUpFromLeftFlowerPoses.of(51.591991453, 129.712221768, 90.000000000); // role=anchor anchor=2 locked=false
    private final Pose pickUpFromLeftFlowerControl3_1 = pickUpFromLeftFlowerPoses.of(32.877223790, 117.057474110, 0.000000000); // role=control anchor=2 control=0 locked=false
    
    public Path pickUpFromLeftFlower() {
        return Paths.path(
            Paths.curve(goToFlowerPoint2, pickUpFromLeftFlowerControl2_1, pickUpFromLeftFlowerPoint2).linear(goToFlowerPoint2, pickUpFromLeftFlowerPoint2),
            Paths.curve(pickUpFromLeftFlowerPoint2, pickUpFromLeftFlowerControl3_1, pickUpFromLeftFlowerPoint3).linear(pickUpFromLeftFlowerPoint2, pickUpFromLeftFlowerPoint3)
        );
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"PickUpFormBackRow","color":"#04425d","method":"pickUpFormBackRow"}
    private final PoseFactory pickUpFormBackRowPoses = PoseFactory.degrees();
    public final Pose pickUpFormBackRowPoint1 = pickUpFormBackRowPoses.of(55.156709103, 117.413945875, 270.000000000); // role=anchor anchor=0 locked=false
    public final Pose pickUpFormBackRowPoint2 = pickUpFormBackRowPoses.of(8.993615535, 9.581236960, 270.000000000); // role=anchor anchor=1 locked=false
    private final Pose pickUpFormBackRowControl2_1 = pickUpFormBackRowPoses.of(17.727173778, 107.254500572, 0.000000000); // role=control anchor=1 control=0 locked=false
    private final Pose pickUpFormBackRowControl2_2 = pickUpFormBackRowPoses.of(33.411931438, 43.802526401, 0.000000000); // role=control anchor=1 control=1 locked=false
    
    public Path pickUpFormBackRow() {
        return Paths.curve(pickUpFormBackRowPoint1, pickUpFormBackRowControl2_1, pickUpFormBackRowControl2_2, pickUpFormBackRowPoint2).linear(pickUpFormBackRowPoint1, pickUpFormBackRowPoint2);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"ParkNoTipOrTime","color":"#38bdf8","method":"parkNoTipOrTime"}
    private final PoseFactory parkNoTipOrTimePoses = PoseFactory.degrees();
    public final Pose parkNoTipOrTimePoint2 = parkNoTipOrTimePoses.of(12.914804950, 120.265719995, 270.000000000); // role=anchor anchor=1 locked=false
    
    public Path parkNoTipOrTime() {
        return Paths.line(pickUpFormBackRowPoint1, parkNoTipOrTimePoint2).linear(pickUpFormBackRowPoint1, parkNoTipOrTimePoint2);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"CheckIsTippedFar","color":"#38bdf8","method":"checkIsTippedFar"}
    private final PoseFactory checkIsTippedFarPoses = PoseFactory.degrees();
    
    public Path checkIsTippedFar() {
        return Paths.line(pickUpFromLeftFlowerPoint3, pickUpFormBackRowPoint1).linear(pickUpFromLeftFlowerPoint3, pickUpFormBackRowPoint1);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"CheckIsTipped","color":"#fb923c","method":"checkIsTipped"}
    private final PoseFactory checkIsTippedPoses = PoseFactory.degrees();
    
    public Path checkIsTipped() {
        return Paths.line(startToLaunchPoint2, goToFlowerPoint1).linear(startToLaunchPoint2, goToFlowerPoint1);
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"BackToMain","color":"#4ade80","method":"backToMain"}
    private final PoseFactory backToMainPoses = PoseFactory.degrees();
    public final Pose backToMainPoint2 = backToMainPoses.of(32.342516143, 26.513645798, 270.000000000); // role=anchor anchor=1 locked=false
    
    public Path backToMain() {
        return Paths.path(
            Paths.line(noTipGardenPickUpPoint2, backToMainPoint2).linear(noTipGardenPickUpPoint2, backToMainPoint2),
            Paths.line(backToMainPoint2, goToFlowerPoint2).linear(backToMainPoint2, goToFlowerPoint2)
        );
    }
    // endPlannerSegment
    
    // plannerSegment={"name":"Park","color":"#fb923c","method":"park"}
    private final PoseFactory parkPoses = PoseFactory.degrees();
    public final Pose parkPoint2 = parkPoses.of(12.201861420, 92.639158207, 270.000000000); // role=anchor anchor=1 locked=false
    private final Pose parkControl2_1 = parkPoses.of(33.768403203, 48.258423463, 0.000000000); // role=control anchor=1 control=0 locked=false
    
    public Path park() {
        return Paths.curve(pickUpFormBackRowPoint2, parkControl2_1, parkPoint2).linear(pickUpFormBackRowPoint2, parkPoint2);
    }
    // endPlannerSegment
}


package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class base  {// to save common data and function.

    public final double ticksPerDegree =113.7777; // 114.02
    public double timerecord;

    public double testPidPower = 0, testFFpower = 0;


    private PIDController drivePID = new PIDController(0.015,0,0.0008);
    //   private PIDController drivePID = new PIDController(0.01,0,0.0008);

    public final double driveKs = 0.13;
   public ElapsedTime basetime = new ElapsedTime();
    double []   currentBuffer= {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

    boolean rotating = false;
    InterpLUT Flylut = new InterpLUT();
    InterpLUT Hoodlut = new InterpLUT();
    double dist = 0;
    public final double flyp = 0.012, flyi=0, flyd = 0, flyv = 0.00036, flys = 0.04;

    public final double intakeP = 0.0006, intakeI= 0, intakeD = 0, intakeV = 0.00038, intakeS = 0.05;



    public final double flipperExtend = 0.77, flipperCollapse = 0.4,flippermid=0.5;

   public final double blockClose = 0.42, blockOpen = 0.13;


    public static final double  startX1 = -16.01 , startY1=-62.3,starH1=-90;// = -55.49;


     public final PoseFactory p = PoseFactory.degrees();
     //12.7,12.1  ,     19.3
    public double targetX = -12.7, targetY = -16;//-70.6+55
    public double targetXredl = targetX, targetYredl = targetY;
    public double targetXredh = targetX, targetYredh = -targetY;
    public double targetXbluel = -targetX, targetYbluel = targetY;
    public double targetXblueh = -targetX, targetYblueh = -targetY;
  //  public double targetHeading = 0,currentHeading=0;
    public Pose startPosered1 = p.of(startX1,startY1,starH1);
    public Pose startPoseblue1 = p.of(-startX1,-startY1,-starH1);



    public  Pose targetPoseredl = p.of(targetXredl,targetYredl,180);
    public  Pose targetPoseredh = p.of(targetXredh,targetYredh,0);
    public  Pose targetPosebluel = p.of(targetXbluel,targetYbluel,180);
    public  Pose targetPoseblueh = p.of(targetXblueh,targetYblueh,0);

    public boolean colorRed=true;



    public double Xred = 58, Xb = Xred + 24;

    public double Yback = 54, Yfront = Yback + 2*18;
    public double avgCurrent;





    public final int WINDOW_SIZE=10;
    public int bufferIndex=0,sampleCount=1;
    public Follower follower;

    public double flyCurrentVel = 0, targetFlyVel = 0;
    public boolean outtakePhase=false,timer=false,aligNing=false,driVeable=true, intakeTimer = false, outtakeTimer = false;
    private boolean flipperFlag=false,recevieinfo=false;

    double[] stoptime = new double[]{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};






   public Pose startpos(boolean red){

    Pose st;
    if(red) st=startPosered1;
    else  st=startPoseblue1;
   return st;

   }


    public double flooralign(double cheading ,double theading){

        double turnPower=0;
        double error=theading-cheading ;




        if (Math.abs(error) > 180) error =-Math.signum(error) *Math.abs(360-Math.abs(error));// change rotation direction
        if (Math.abs(error)< 1)return turnPower;
        turnPower= drivePID.calculate(error);

        turnPower+= Math.signum(turnPower) * driveKs;
//
//        testPidPower = drivePID.calculate(error);
//        testFFpower = Math.signum(turnPower) * driveKs;

        return turnPower;

    }

    public double flyPIDF(double currentVel, double targetVel){
        double velError = targetVel-currentVel;
        double pid = flyp * velError;
        double ff = flyv * targetVel + Math.signum(velError) * flys;

//        telemetry.addData("flypid power" , pid + ff);
//        dashboardTelemetry.addData("Total power", pid+ff);
//        dashboardTelemetry.addData("PID", pid);
//        dashboardTelemetry.addData("FF", ff);

        return pid + ff;
    }

    public double intakePIDF(double currentVel, double targetVel){

       if (Math.abs(targetVel) < 20) return 0.0;
        double velError = targetVel-currentVel;
        double pid = intakeP * velError;
        double ff = intakeV * targetVel + Math.signum(velError) * intakeS;


        return pid + ff;
    }

    public double updateCurrentFilter(double value) {

        currentBuffer[bufferIndex] = value;

        bufferIndex =
                (bufferIndex + 1) % WINDOW_SIZE;

        if (sampleCount < WINDOW_SIZE) {
            sampleCount++;
        }

        double sum = 0;

        for (int i = 0; i < sampleCount; i++) {

            sum += currentBuffer[i];

        }
        avgCurrent = sum / sampleCount;

       return avgCurrent ;

    }


    public boolean timer(double period ) {

        if (period == 0) {
             timerecord= basetime.milliseconds();
            return false;
        }
        return basetime.milliseconds() - timerecord > period;

    }

    public double flySpeed(double dist){
        if (dist < 72 && dist > 22.1) {

            return Flylut.get(dist);// Tx offset

//            Tx_offset=0;

        }
        else return 1130;


    }
    public double flyHood(double dist){
        if (dist < 73 && dist > 22.1) {

            return Hoodlut.get(dist);

//            Tx_offset=0;

        }
        else return 0.34;//1500
    }


   public void LUT_init(){




//       Flylut.add(0 , 900); Hoodlut.add(0 , 0.31);
//       Flylut.add(27.22 , 1070); Hoodlut.add(27.22 , 0.32);
//       Flylut.add(43.955 , 1120); Hoodlut.add(43.955 , 0.338);
//       Flylut.add(59.22,1190); Hoodlut.add(59.22,0.345);
//       Flylut.add(78.38,1280); Hoodlut.add(78.38,0.38);
//       Flylut.add(200,1400); Hoodlut.add(200,0.39);

       Flylut.add(0 , 900); Hoodlut.add(0 , 0.31);
       Flylut.add(22.2 , 1040); Hoodlut.add(22.2 , 0.31);
       Flylut.add(27.26 , 1050); Hoodlut.add(27.26 , 0.315);
       Flylut.add(35.21,1070); Hoodlut.add(35.21,0.33);
       Flylut.add(42.6,1090); Hoodlut.add(42.6,0.34);
       Flylut.add(50.28,1110); Hoodlut.add(50.28,0.345);
       Flylut.add(58.94,1140); Hoodlut.add(58.94,0.35);
       Flylut.add(71.9,1200); Hoodlut.add(71.9,0.37);
       Flylut.add(200,1240); Hoodlut.add(200,0.38);

        Flylut.createLUT();
        Hoodlut.createLUT();

    }


}



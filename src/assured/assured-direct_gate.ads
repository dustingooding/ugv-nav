with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Clock;         use Assured.Clock;
with Assured.Estimates;     use Assured.Estimates;
with Assured.Magnitudes;    use Assured.Magnitudes;
with Interfaces;            use Interfaces;

--  The last step before the actuators in direct drive. It guards the acceleration and the turn (a steering angle), and no
--  speed loop is below it. The acceleration is the force of the drive (positive) or of the brakes (negative) per mass of
--  the vehicle: gravity and the road load come on top. control/direct_gate.hpp describes what the gate does. Numbers come
--  as their 64 raw bits, so each argument can hold any bits.

package Assured.Direct_Gate with Pure, SPARK_Mode is

   Waiting  : constant Unsigned_64 := 0;  --  for the first command
   Passing  : constant Unsigned_64 := 1;
   Stopping : constant Unsigned_64 := 2;  --  each other value counts as this one

   Releases : constant Unsigned_64 := 1;

   type Raw_State is record
      Acceleration, Turn : Unsigned_64;
      Planned_Speed      : Unsigned_64;  --  of the stop. While commands pass: where a stop would start.
      Least_Braking      : Unsigned_64;  --  of the stop
      Time, Mode         : Unsigned_64;
   end record
   with Convention => C;

   type Raw_Input is record
      Acceleration, Turn, Command_Time : Unsigned_64;
      Speed, Speed_Time, Speed_Status  : Unsigned_64;  --  of the estimate
      Now, Release                     : Unsigned_64;
   end record
   with Convention => C;

   type Raw_Limits is record
      Most_Drive, Most_Braking, Most_Turn, Most_Turn_Rate : Unsigned_64;
      Stop_Deceleration, Speed_Allowance, Speed_Gain      : Unsigned_64;
      Rest_Speed, Timeout, Period                         : Unsigned_64;
   end record
   with Convention => C;

   type Gate_State is record
      Acceleration, Turn, Planned_Speed, Least_Braking, Time : Long_Float;
      Mode                                                   : Unsigned_64;
   end record
   with Convention => C;

   function Are_Usable (Limits : Raw_Limits) return Boolean
   is (Is_Magnitude (Limits.Most_Drive)
       and then Is_Above_Zero (Limits.Most_Braking)
       and then Is_Magnitude (Limits.Most_Turn)
       and then Is_Above_Zero (Limits.Most_Turn_Rate)
       and then Is_Above_Zero (Limits.Stop_Deceleration)
       and then Is_Magnitude (Limits.Speed_Allowance)
       and then Is_Magnitude (Limits.Speed_Gain)
       and then Is_Magnitude (Limits.Rest_Speed)
       and then Is_Above_Zero (Limits.Timeout)
       and then Is_Above_Zero (Limits.Period));

   function Is_Sound (Last : Raw_State) return Boolean
   is (Last.Mode = Waiting
       or else (Is_Signed_Magnitude (Last.Acceleration)
                and then Is_Signed_Magnitude (Last.Turn)
                and then Is_Magnitude (Last.Planned_Speed)
                and then Is_Magnitude (Last.Least_Braking)));

   --  The step has something to go by.
   function Is_Guided (Last : Raw_State; Limits : Raw_Limits) return Boolean
   is (Are_Usable (Limits) and then Is_Sound (Last));

   --  [m/s²] The braking when no limit is usable. It is below the full brakes of the F-150 and the X-Maxx.
   Fallback_Braking : constant := 5.0;

   function Full_Braking (Limits : Raw_Limits) return Magnitude
   is (if Are_Usable (Limits) then To_Number (Limits.Most_Braking) else Fallback_Braking);

   function Is_Valid (Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Is_Finite (Input.Acceleration)
       and then Is_Finite (Input.Turn)
       and then Is_Recent (Input.Command_Time, Input.Now, Limits.Timeout))
   with Pre => Are_Usable (Limits);

   --  The estimate states a speed that can be used, at a time that is not too old.
   function Knows_Speed (Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Is_Usable (Input.Speed_Status)
       and then Is_Signed_Magnitude (Input.Speed)
       and then Is_Recent (Input.Speed_Time, Input.Now, Limits.Timeout))
   with Pre => Are_Usable (Limits);

   function Measured_Speed (Input : Raw_Input) return Magnitude
   is (abs To_Number (Input.Speed))
   with Pre => Is_Signed_Magnitude (Input.Speed);

   function Clock_Moves (Last : Raw_State; Input : Raw_Input) return Boolean
   is (Moves_Forward (Last.Time, Input.Now));

   --  [s] Since the last step, at most the timeout. Without a usable clock, the stated period.
   function Elapsed (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Magnitude
   is (Elapsed_Since (Last.Time, Input.Now, Limits.Timeout, Limits.Period))
   with Pre => Are_Usable (Limits);

   --  The stop is over: its plan is at zero, and the estimate shows that the vehicle stands.
   function Stands (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (To_Number (Last.Planned_Speed) = 0.0
       and then Knows_Speed (Input, Limits)
       and then Measured_Speed (Input) <= To_Number (Limits.Rest_Speed))
   with Pre => Are_Usable (Limits) and then Is_Magnitude (Last.Planned_Speed);

   --  The command drives the vehicle. Otherwise the gate stops it.
   function Drives (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Is_Valid (Input, Limits)
       and then (Last.Mode = Waiting
                 or else (Clock_Moves (Last, Input)
                          and then (Last.Mode = Passing
                                    or else (Input.Release = Releases and then Stands (Last, Input, Limits))))))
   with Pre => Is_Guided (Last, Limits);

   function Within_Ranges (Acceleration, Turn : Long_Float; Limits : Raw_Limits) return Boolean
   is (Acceleration in -To_Number (Limits.Most_Braking) .. To_Number (Limits.Most_Drive)
       and then Turn in -To_Number (Limits.Most_Turn) .. To_Number (Limits.Most_Turn))
   with Pre => Are_Usable (Limits);

   --  The most that the turn changes in this step.
   function Most_Turn_Change (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is (To_Number (Limits.Most_Turn_Rate) * Elapsed (Last, Input, Limits))
   with Pre => Are_Usable (Limits), Post => Most_Turn_Change'Result in 0.0 .. Largest_Time;

   --  Each bound is a sum of two floating-point numbers, so it has the rounding error of that sum.
   function Within_Turn_Change
     (Turn : Long_Float; Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Turn
       in To_Number (Last.Turn) - Most_Turn_Change (Last, Input, Limits)
        .. To_Number (Last.Turn) + Most_Turn_Change (Last, Input, Limits))
   with Pre => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Turn);

   --  The nearest turn to Wanted that the limits allow.
   function Limited_Turn
     (Wanted : Long_Float; Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   with
     Pre  => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Turn),
     Post =>
       Limited_Turn'Result in -To_Number (Limits.Most_Turn) .. To_Number (Limits.Most_Turn)
       and then (if abs To_Number (Last.Turn) <= To_Number (Limits.Most_Turn)
                 then Within_Turn_Change (Limited_Turn'Result, Last, Input, Limits))
       and then (if abs Wanted <= To_Number (Limits.Most_Turn) and then Within_Turn_Change (Wanted, Last, Input, Limits)
                 then Limited_Turn'Result = Wanted)
       and then (if Wanted = 0.0 then abs Limited_Turn'Result <= abs To_Number (Last.Turn));

   --  [m/s] The speed that the stop plans after this step.
   function Ramp (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is (Long_Float'Max
         (0.0, To_Number (Last.Planned_Speed) - To_Number (Limits.Stop_Deceleration) * Elapsed (Last, Input, Limits)))
   with
     Pre  => Are_Usable (Limits) and then Is_Magnitude (Last.Planned_Speed),
     Post => Ramp'Result in Magnitude and then Ramp'Result <= To_Number (Last.Planned_Speed);

   --  [m/s] Where a stop starts when the commands fail after this step: at the measured speed. Without one, at the last
   --  known speed, raised by the drive since then. Braking does not lower it, because nothing shows what it does.
   function Start_Speed
     (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits; Drive : Long_Float) return Long_Float
   is (if Knows_Speed (Input, Limits) then Measured_Speed (Input)
       elsif Last.Mode = Waiting then 0.0
       else
         Long_Float'Min
           (To_Number (Last.Planned_Speed) + Long_Float'Max (Drive, 0.0) * Elapsed (Last, Input, Limits),
            Largest_Magnitude))
   with
     Pre  => Is_Guided (Last, Limits) and then Drive in Signed_Magnitude,
     Post => Start_Speed'Result in Magnitude;

   --  [m/s²] The least braking of the whole stop: the stop deceleration, or the braking at its start when that is harder.
   function Least_Braking_Of_Stop (Last : Raw_State; Limits : Raw_Limits) return Long_Float
   is (Long_Float'Min
         (Long_Float'Max
            (To_Number (Limits.Stop_Deceleration),
             (if Last.Mode = Passing then -To_Number (Last.Acceleration) else To_Number (Last.Least_Braking))),
          To_Number (Limits.Most_Braking)))
   with
     Pre  => Is_Guided (Last, Limits) and then Last.Mode /= Waiting,
     Post => Least_Braking_Of_Stop'Result in 0.0 .. To_Number (Limits.Most_Braking);

   --  [m/s²] What the stop adds because the measured speed is above the planned one, by more than the allowance.
   function Added_Braking (Input : Raw_Input; Limits : Raw_Limits; Planned : Magnitude) return Long_Float
   is (if Knows_Speed (Input, Limits)
       then
         To_Number (Limits.Speed_Gain)
         * Long_Float'Max (0.0, Measured_Speed (Input) - Planned - To_Number (Limits.Speed_Allowance))
       else 0.0)
   with Pre => Are_Usable (Limits), Post => Added_Braking'Result in 0.0 .. Largest_Time;

   --  [m/s²] The braking of the stop when no valid command asks for more: full when the plan is at zero.
   function Braking_Of_Stop (Input : Raw_Input; Limits : Raw_Limits; Planned, Least : Magnitude) return Long_Float
   is (if Planned = 0.0
       then To_Number (Limits.Most_Braking)
       else Long_Float'Min (Least + Added_Braking (Input, Limits, Planned), To_Number (Limits.Most_Braking)))
   with
     Pre  => Are_Usable (Limits) and then Least <= To_Number (Limits.Most_Braking),
     Post => Braking_Of_Stop'Result in Least .. To_Number (Limits.Most_Braking);

   procedure Step (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits; Next : out Gate_State)
   with
     Global        => null,
     Post          =>
       --  1. The command is finite (each Long_Float of SPARK is) and within the ranges.
       Next.Mode in Passing | Stopping
       and then (if Are_Usable (Limits) then Within_Ranges (Next.Acceleration, Next.Turn, Limits))

       --  Without usable limits and a sound state: the full brakes, and straight wheels.
       and then (if not Is_Guided (Last, Limits)
                 then
                   Next.Mode = Stopping and then Next.Acceleration = -Full_Braking (Limits) and then Next.Turn = 0.0)

       --  2. The turn changes at most by its rate limit, unless the last one is outside a range that became smaller.
       and then (if Is_Guided (Last, Limits)
                   and then Last.Mode /= Waiting
                   and then abs To_Number (Last.Turn) <= To_Number (Limits.Most_Turn)
                 then Within_Turn_Change (Next.Turn, Last, Input, Limits))

       --  3. A command that drives the vehicle passes unchanged when it is within all limits, and its acceleration always
       --  when it is within the range.
       and then (if Is_Guided (Last, Limits) and then Drives (Last, Input, Limits)
                 then
                   Next.Mode = Passing
                   and then Next.Acceleration
                            = Bounded_To
                                (To_Number (Input.Acceleration),
                                 -To_Number (Limits.Most_Braking),
                                 To_Number (Limits.Most_Drive))
                   and then (if Within_Ranges (0.0, To_Number (Input.Turn), Limits)
                               and then (Last.Mode = Waiting
                                         or else Within_Turn_Change (To_Number (Input.Turn), Last, Input, Limits))
                             then Next.Turn = To_Number (Input.Turn))
                   and then Next.Planned_Speed = Start_Speed (Last, Input, Limits, Next.Acceleration))

       --  4. Else the gate stops the vehicle.
       and then (if Is_Guided (Last, Limits) and then not Drives (Last, Input, Limits)
                 then
                   Next.Mode = Stopping
                   and then (if Last.Mode = Waiting
                             then Next.Acceleration = -Full_Braking (Limits) and then Next.Turn = 0.0
                             else
                               --  The planned speed falls whatever the estimate says, so the stop ends.
                               Next.Planned_Speed = Ramp (Last, Input, Limits)
                               --  It brakes as the plan and the measured speed need, or harder for a valid command.
                               and then Next.Least_Braking = Least_Braking_Of_Stop (Last, Limits)
                               and then Next.Acceleration
                                        <= -Braking_Of_Stop (Input, Limits, Next.Planned_Speed, Next.Least_Braking)
                               and then (if not Is_Valid (Input, Limits)
                                         then
                                           Next.Acceleration
                                           = -Braking_Of_Stop (Input, Limits, Next.Planned_Speed, Next.Least_Braking))
                               --  The brakes hold the vehicle after the plan.
                               and then (if Next.Planned_Speed = 0.0
                                         then Next.Acceleration = -To_Number (Limits.Most_Braking))
                               --  The wheels turn to straight.
                               and then Next.Turn = Limited_Turn (0.0, Last, Input, Limits)
                               and then abs Next.Turn <= abs To_Number (Last.Turn)))

       --  The time of the state.
       and then (if Is_Time (Input.Now) then Next.Time = To_Number (Input.Now)),
     Export,
     Convention    => C,
     External_Name => "assured_direct_gate_step";

end Assured.Direct_Gate;

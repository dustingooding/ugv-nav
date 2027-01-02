with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Clock;         use Assured.Clock;
with Assured.Magnitudes;    use Assured.Magnitudes;
with Interfaces;            use Interfaces;

--  The last step before the drive. It guards the speed and the yaw rate that go to an autopilot in guided mode.
--  control/command_gate.hpp describes what it does. Numbers come as their 64 raw bits, so each argument can hold any bits.

package Assured.Command_Gate with Pure, SPARK_Mode is

   Waiting  : constant Unsigned_64 := 0;  --  for the first command
   Passing  : constant Unsigned_64 := 1;
   Stopping : constant Unsigned_64 := 2;  --  each other value counts as this one

   Releases : constant Unsigned_64 := 1;

   type Raw_State is record
      Speed, Yaw_Rate, Time, Mode : Unsigned_64;
   end record
   with Convention => C;

   type Raw_Input is record
      Speed, Yaw_Rate, Command_Time, Now, Release : Unsigned_64;
   end record
   with Convention => C;

   type Raw_Limits is record
      Most_Speed, Most_Reverse_Speed, Most_Yaw_Rate, Most_Yaw_Acceleration, Stop_Deceleration, Command_Timeout, Period :
        Unsigned_64;
   end record
   with Convention => C;

   type Gate_State is record
      Speed, Yaw_Rate, Time : Long_Float;
      Mode                  : Unsigned_64;
   end record
   with Convention => C;

   function Are_Usable (Limits : Raw_Limits) return Boolean
   is (Is_Magnitude (Limits.Most_Speed)
       and then Is_Magnitude (Limits.Most_Reverse_Speed)
       and then Is_Magnitude (Limits.Most_Yaw_Rate)
       and then Is_Magnitude (Limits.Most_Yaw_Acceleration)
       and then Is_Above_Zero (Limits.Stop_Deceleration)
       and then Is_Above_Zero (Limits.Command_Timeout)
       and then Is_Above_Zero (Limits.Period));

   function Is_Sound (Last : Raw_State) return Boolean
   is (Last.Mode = Waiting or else (Is_Signed_Magnitude (Last.Speed) and then Is_Signed_Magnitude (Last.Yaw_Rate)));

   --  The step has something to go by. Without it, the gate commands no speed and no yaw rate at once.
   function Is_Guided (Last : Raw_State; Limits : Raw_Limits) return Boolean
   is (Are_Usable (Limits) and then Is_Sound (Last));

   function Is_Valid (Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Is_Finite (Input.Speed)
       and then Is_Finite (Input.Yaw_Rate)
       and then Is_Recent (Input.Command_Time, Input.Now, Limits.Command_Timeout))
   with Pre => Are_Usable (Limits);

   function Clock_Moves (Last : Raw_State; Input : Raw_Input) return Boolean
   is (Moves_Forward (Last.Time, Input.Now));

   --  [s] Since the last step, at most the command timeout. Without a usable clock, the stated period.
   function Elapsed (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Magnitude
   is (Elapsed_Since (Last.Time, Input.Now, Limits.Command_Timeout, Limits.Period))
   with Pre => Are_Usable (Limits);

   --  [rad/s] The most that the yaw rate changes in this step.
   function Most_Turn_Change (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is (To_Number (Limits.Most_Yaw_Acceleration) * Elapsed (Last, Input, Limits))
   with Pre => Are_Usable (Limits), Post => Most_Turn_Change'Result in 0.0 .. Largest_Time;

   --  The command drives the vehicle. Otherwise the gate stops it.
   function Drives (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Is_Valid (Input, Limits)
       and then (Last.Mode = Waiting
                 or else (Clock_Moves (Last, Input)
                          and then (Last.Mode = Passing
                                    or else (Input.Release = Releases and then To_Number (Last.Speed) = 0.0)))))
   with Pre => Is_Guided (Last, Limits);

   function Within_Ranges (Speed, Yaw_Rate : Long_Float; Limits : Raw_Limits) return Boolean
   is (Speed in -To_Number (Limits.Most_Reverse_Speed) .. To_Number (Limits.Most_Speed)
       and then Yaw_Rate in -To_Number (Limits.Most_Yaw_Rate) .. To_Number (Limits.Most_Yaw_Rate))
   with Pre => Are_Usable (Limits);

   --  The last command drives the vehicle forward, or backward. At a command of no speed, it does neither.
   function Was_Forward (Last : Raw_State) return Boolean
   is (Last.Mode /= Waiting and then To_Number (Last.Speed) > 0.0)
   with Pre => Last.Mode = Waiting or else Is_Finite (Last.Speed);

   function Was_Backward (Last : Raw_State) return Boolean
   is (Last.Mode /= Waiting and then To_Number (Last.Speed) < 0.0)
   with Pre => Last.Mode = Waiting or else Is_Finite (Last.Speed);

   --  The range of the next speed: a command changes the direction of the vehicle only through a command of no speed.
   function Lowest_Speed (Last : Raw_State; Limits : Raw_Limits) return Long_Float
   is (if Was_Forward (Last) then 0.0 else -To_Number (Limits.Most_Reverse_Speed))
   with Pre => Is_Guided (Last, Limits), Post => Lowest_Speed'Result in -Largest_Magnitude .. 0.0;

   function Highest_Speed (Last : Raw_State; Limits : Raw_Limits) return Long_Float
   is (if Was_Backward (Last) then 0.0 else To_Number (Limits.Most_Speed))
   with Pre => Is_Guided (Last, Limits), Post => Highest_Speed'Result in Magnitude;

   --  Each bound is a sum of two floating-point numbers, so it has the rounding error of that sum.
   function Within_Turn_Change
     (Yaw_Rate : Long_Float; Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Boolean
   is (Yaw_Rate
       in To_Number (Last.Yaw_Rate) - Most_Turn_Change (Last, Input, Limits)
        .. To_Number (Last.Yaw_Rate) + Most_Turn_Change (Last, Input, Limits))
   with Pre => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Yaw_Rate);

   --  The nearest yaw rate to Wanted that the limits allow.
   function Limited_Yaw_Rate
     (Wanted : Long_Float; Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   with
     Pre  => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Yaw_Rate),
     Post =>
       Within_Ranges (0.0, Limited_Yaw_Rate'Result, Limits)
       and then (if abs To_Number (Last.Yaw_Rate) <= To_Number (Limits.Most_Yaw_Rate)
                 then Within_Turn_Change (Limited_Yaw_Rate'Result, Last, Input, Limits))
       and then (if Within_Ranges (0.0, Wanted, Limits) and then Within_Turn_Change (Wanted, Last, Input, Limits)
                 then Limited_Yaw_Rate'Result = Wanted);

   --  The stop has the direction of the last command, so the next functions have the magnitude of its speed.

   function Most_Speed_Of_Stop (Last : Raw_State; Limits : Raw_Limits) return Magnitude
   is (if To_Number (Last.Speed) < 0.0
       then To_Number (Limits.Most_Reverse_Speed)
       else To_Number (Limits.Most_Speed))
   with Pre => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Speed);

   --  The commanded speed the way of the last one. It is below zero when the command asks for the other way.
   function Speed_Along (Input : Raw_Input; Last : Raw_State) return Long_Float
   is (if To_Number (Last.Speed) < 0.0 then -To_Number (Input.Speed) else To_Number (Input.Speed))
   with Pre => Is_Finite (Input.Speed) and then Is_Finite (Last.Speed);

   --  The speed of the stop when no valid command asks for less.
   function Ramp (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is (Long_Float'Max
         (0.0,
          Long_Float'Min (abs To_Number (Last.Speed), Most_Speed_Of_Stop (Last, Limits))
          - To_Number (Limits.Stop_Deceleration) * Elapsed (Last, Input, Limits)))
   with
     Pre  => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Speed),
     Post =>
       Ramp'Result in Magnitude
       and then Ramp'Result <= abs To_Number (Last.Speed)
       and then Ramp'Result <= Most_Speed_Of_Stop (Last, Limits);

   --  The speed of the stop.
   function Stop_Speed (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is (if Is_Valid (Input, Limits) and then Clock_Moves (Last, Input)
       then Long_Float'Min (Ramp (Last, Input, Limits), Long_Float'Max (Speed_Along (Input, Last), 0.0))
       else Ramp (Last, Input, Limits))
   with
     Pre  => Are_Usable (Limits) and then Is_Signed_Magnitude (Last.Speed),
     Post => Stop_Speed'Result in Magnitude and then Stop_Speed'Result <= Ramp (Last, Input, Limits);

   Crawl_Speed : constant := 0.001;  --  [m/s]

   --  The yaw rate that keeps the curvature of the last command at a lower speed. Both speeds are magnitudes. From a crawl,
   --  the stop turns to no yaw rate.
   function Yaw_Rate_Of_Same_Curvature (Speed, Last_Speed : Magnitude; Last_Rate : Signed_Magnitude) return Long_Float
   is (if Last_Speed > Crawl_Speed then Last_Rate * (Speed / Last_Speed) else 0.0)
   with Pre => Speed <= Last_Speed;

   procedure Step (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits; Next : out Gate_State)
   with
     Global        => null,
     Post          =>
       --  1. The command is finite (each Long_Float of SPARK is) and within the ranges.
       Next.Mode in Passing | Stopping
       and then (if Are_Usable (Limits) then Within_Ranges (Next.Speed, Next.Yaw_Rate, Limits))

       --  The vehicle changes its direction only through a command of no speed.
       and then (if Is_Guided (Last, Limits)
                 then Next.Speed in Lowest_Speed (Last, Limits) .. Highest_Speed (Last, Limits))

       --  Without usable limits and a sound state: no speed and no yaw rate.
       and then (if not Is_Guided (Last, Limits)
                 then Next.Speed = 0.0 and then Next.Yaw_Rate = 0.0 and then Next.Mode = Stopping)

       --  2. The yaw rate changes at most by its rate limit, unless the last one is outside a range that became smaller.
       and then (if Is_Guided (Last, Limits)
                   and then Last.Mode /= Waiting
                   and then abs To_Number (Last.Yaw_Rate) <= To_Number (Limits.Most_Yaw_Rate)
                 then Within_Turn_Change (Next.Yaw_Rate, Last, Input, Limits))

       --  3. A command that drives the vehicle passes unchanged when it is within all limits, and its speed always when it
       --  is within the range.
       and then (if Is_Guided (Last, Limits) and then Drives (Last, Input, Limits)
                 then
                   Next.Mode = Passing
                   and then Next.Speed
                            = Long_Float'Min
                                (Long_Float'Max (To_Number (Input.Speed), Lowest_Speed (Last, Limits)),
                                 Highest_Speed (Last, Limits))
                   and then (if Within_Ranges (Next.Speed, To_Number (Input.Yaw_Rate), Limits)
                               and then (Last.Mode = Waiting
                                         or else Within_Turn_Change (To_Number (Input.Yaw_Rate), Last, Input, Limits))
                             then Next.Yaw_Rate = To_Number (Input.Yaw_Rate)))

       --  4. Else the gate stops the vehicle: the speed falls on the ramp, or below it to a slower valid command.
       and then (if Is_Guided (Last, Limits) and then not Drives (Last, Input, Limits)
                 then
                   Next.Mode = Stopping
                   and then (if Last.Mode = Waiting
                             then Next.Speed = 0.0 and then Next.Yaw_Rate = 0.0
                             else
                               abs Next.Speed = Stop_Speed (Last, Input, Limits)
                               and then abs Next.Speed <= Ramp (Last, Input, Limits)
                               and then abs Next.Speed <= abs To_Number (Last.Speed)
                               and then Next.Yaw_Rate
                                        = Limited_Yaw_Rate
                                            (Yaw_Rate_Of_Same_Curvature
                                               (abs Next.Speed, abs To_Number (Last.Speed), To_Number (Last.Yaw_Rate)),
                                             Last,
                                             Input,
                                             Limits)))

       --  The time of the state.
       and then (if Is_Time (Input.Now) then Next.Time = To_Number (Input.Now)),
     Export,
     Convention    => C,
     External_Name => "assured_command_gate_step";

end Assured.Command_Gate;

with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Clock;         use Assured.Clock;
with Assured.Flags;         use Assured.Flags;
with Interfaces;            use Interfaces;

--  The latch of the emergency stop, and the gear that it holds in Park. control/emergency_stop.hpp describes what it does.
--  Only Release ends the stop: the contract of each other operation keeps it.

package Assured.Emergency_Stop with Pure, SPARK_Mode is

   Park  : constant Unsigned_64 := 0;  --  each other value counts as this one
   Drive : constant Unsigned_64 := 1;

   --  control::EmergencyStopCause has more causes. The latch only keeps them.
   Solver_Failures : constant Unsigned_64 := 1;

   type Raw_State is record
      Gear          : Unsigned_64;
      Latched       : Unsigned_64;  --  No, or the emergency stop is latched
      Cause         : Unsigned_64;  --  of the emergency stop, while it is latched
      Failing       : Unsigned_64;  --  Yes, or the last solve was usable
      Failing_Since : Unsigned_64;  --  [s] the first failed solve without a usable one since, while Failing
   end record
   with Convention => C;

   function Is_Latched (State : Raw_State) return Boolean
   is (State.Latched /= No);

   function Gear_Of (State : Raw_State) return Unsigned_64
   is (if State.Gear = Drive and then not Is_Latched (State) then Drive else Park);

   --  The gear is Park while the emergency stop is latched. Each operation gives a sound state, from any state.
   function Is_Sound (State : Raw_State) return Boolean
   is ((State.Latched = No or else State.Latched = Yes) and then State.Gear = Gear_Of (State));

   function Same_Solves (Left, Right : Raw_State) return Boolean
   is (Left.Failing = Right.Failing and then Left.Failing_Since = Right.Failing_Since);

   --  The first cause stays.
   function Is_Latched_By (Next, Last : Raw_State; Cause : Unsigned_64) return Boolean
   is (Next.Latched = Yes
       and then Next.Gear = Park
       and then Next.Cause = (if Is_Latched (Last) then Last.Cause else Cause));

   procedure Engage (Last : Raw_State; Cause : Unsigned_64; Next : out Raw_State)
   with
     Global        => null,
     Post          => Is_Sound (Next) and then Is_Latched_By (Next, Last, Cause) and then Same_Solves (Next, Last),
     Export,
     Convention    => C,
     External_Name => "assured_emergency_stop_engage";

   --  The gear of a vehicle that was stopped stays Park. The count of failed solves starts again.
   procedure Release (Last : Raw_State; Next : out Raw_State)
   with
     Global        => null,
     Post          =>
       Is_Sound (Next)
       and then not Is_Latched (Next)
       and then Next.Gear = Gear_Of (Last)
       and then (if Is_Latched (Last) then Next.Gear = Park)
       and then Next.Failing = No,
     Export,
     Convention    => C,
     External_Name => "assured_emergency_stop_release";

   --  A latched emergency stop refuses Drive: the gear stays Park.
   procedure Request_Gear (Last : Raw_State; Gear : Unsigned_64; Next : out Raw_State)
   with
     Global        => null,
     Post          =>
       Is_Sound (Next)
       and then Is_Latched (Next) = Is_Latched (Last)
       and then Next.Cause = Last.Cause
       and then Next.Gear = (if Gear = Drive and then not Is_Latched (Last) then Drive else Park)
       and then Same_Solves (Next, Last),
     Export,
     Convention    => C,
     External_Name => "assured_emergency_stop_request_gear";

   Time_Tolerance : constant := 1.0E-9;  --  [s]

   --  [s] When the failures started, with a solve that failed at Measured_At.
   function Failures_Start (Last : Raw_State; Measured_At : Unsigned_64) return Unsigned_64
   is (if Last.Failing = Yes then Last.Failing_Since else Measured_At);

   --  The solves failed for the failure time. Failures that cannot be timed count as too long.
   function Fails_Too_Long (Since, Measured_At, Failure_Time : Unsigned_64) return Boolean
   is (not Is_Time (Since)
       or else not Is_Time (Measured_At)
       or else not Is_Time (Failure_Time)
       or else To_Number (Measured_At) - To_Number (Since) >= To_Number (Failure_Time) - Time_Tolerance);

   --  Whether the solve of the cycle measured at Measured_At gave a usable command: Yes, or it failed.
   procedure Report_Solve
     (Last : Raw_State; Measured_At, Usable, Failure_Time : Unsigned_64; Next : out Raw_State)
   with
     Global        => null,
     Post          =>
       Is_Sound (Next)
       and then (if Usable = Yes
                 then Next.Failing = No
                 else Next.Failing = Yes and then Next.Failing_Since = Failures_Start (Last, Measured_At))
       and then (if Usable /= Yes
                   and then Fails_Too_Long (Failures_Start (Last, Measured_At), Measured_At, Failure_Time)
                 then Is_Latched_By (Next, Last, Solver_Failures)
                 else
                   Is_Latched (Next) = Is_Latched (Last)
                   and then Next.Cause = Last.Cause
                   and then Next.Gear = Gear_Of (Last))

       --  No report ends the stop.
       and then (if Is_Latched (Last) then Is_Latched (Next) and then Next.Cause = Last.Cause),
     Export,
     Convention    => C,
     External_Name => "assured_emergency_stop_report_solve";

end Assured.Emergency_Stop;

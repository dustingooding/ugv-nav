with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Clock;         use Assured.Clock;
with Assured.Estimates;     use Assured.Estimates;
with Assured.Flags;         use Assured.Flags;
with Interfaces;            use Interfaces;

--  Whether the control side can drive on the estimate of a cycle, and what it does when it cannot.
--  control/estimate_monitor.hpp describes what it does.

package Assured.Estimate_Monitor with Pure, SPARK_Mode is

   --  [s] An estimate whose time stands still for this long is lost.
   Estimate_Timeout : constant := 0.3;

   --  What the control side does in the cycle.
   Wait_For_Position    : constant Unsigned_64 := 0;  --  no command yet, as for the next two
   Wait_For_Heading     : constant Unsigned_64 := 1;
   Wait_For_Speed       : constant Unsigned_64 := 2;
   Use_Estimate         : constant Unsigned_64 := 3;
   Use_Without_Position : constant Unsigned_64 := 4;  --  the position is carried on
   Carry_On             : constant Unsigned_64 := 5;  --  the emergency stop, on a state carried on

   type Raw_State is record
      Newest     : Raw_Freshness;
      Has_Driven : Unsigned_64;  --  Yes once a cycle gave a command
      Is_Blind   : Unsigned_64;  --  No, or the control side does not use the estimate
   end record
   with Convention => C;

   type Raw_Decision is record
      State    : Raw_State;
      Statuses : Raw_Statuses;  --  of the estimate, checked
      Action   : Unsigned_64;
   end record
   with Convention => C;

   --  The time of the estimate stood still for the timeout.
   function Stands_Still (Freshness : Raw_Freshness; Now : Unsigned_64) return Boolean
   is (not Has_Seen (Freshness) or else Age (Freshness, Now) >= Estimate_Timeout)
   with Pre => Is_Time (Now);

   --  The clock of the control side went back. Then it cannot time the estimate.
   function Runs_Back (Last : Raw_Freshness; Now : Unsigned_64) return Boolean
   is (Has_Seen (Last) and then Age (Last, Now) < 0.0)
   with Pre => Is_Time (Now);

   --  When the control side last got a newer estimate. While it is blind, the time of the estimate can restart.
   function Newest_After (Last : Raw_State; Estimate : Raw_Estimate; Now : Unsigned_64) return Raw_Freshness
   is (Watched (Last.Newest, Estimate, Now, Restarts => Last.Is_Blind /= No));

   --  Nothing shows how the vehicle moves.
   function Is_Lost (Last : Raw_State; Estimate : Raw_Estimate; Now : Unsigned_64) return Boolean
   is (not Is_Time (Now)
       or else Runs_Back (Last.Newest, Now)
       or else Stands_Still (Newest_After (Last, Estimate, Now), Now)
       or else not Is_Usable (Checked (Estimate).Heading)
       or else not Is_Usable (Checked (Estimate).Speed));

   --  Blind from the loss until the release of the emergency stop.
   function Stays_Blind (Last : Raw_State; Stopped : Unsigned_64) return Boolean
   is (Last.Is_Blind /= No and then Stopped /= No);

   function Uses_Speed_And_Heading (Action : Unsigned_64) return Boolean
   is (Action = Use_Estimate or else Action = Use_Without_Position);

   --  One cycle at Now. Stopped: No, or the emergency stop is latched.
   procedure Step
     (Last     : Raw_State;
      Estimate : Raw_Estimate;
      Now      : Unsigned_64;
      Stopped  : Unsigned_64;
      Decision : out Raw_Decision)
   with
     Global        => null,
     Post          =>
       Decision.Statuses = Checked (Estimate)
       and then Decision.Action in Wait_For_Position .. Carry_On

       --  1. The control side uses an estimate only when its speed and its heading are usable numbers, and its time moved
       --  within the timeout. It uses the position only when that is usable too.
       and then (if Uses_Speed_And_Heading (Decision.Action)
                 then
                   Is_Time (Now)
                   and then Is_Time (Estimate.Valid_At)
                   and then Is_Finite (Estimate.Speed)
                   and then Is_Finite (Estimate.Yaw)
                   and then Is_Usable (Estimate.Statuses.Speed)
                   and then Is_Usable (Estimate.Statuses.Heading)
                   and then Has_Seen (Decision.State.Newest)
                   and then Age (Decision.State.Newest, Now) in 0.0 .. Estimate_Timeout
                   and then Age (Decision.State.Newest, Now) < Estimate_Timeout)
       and then (if Decision.Action = Use_Estimate
                 then Is_Placed (Estimate) and then Is_Usable_Position (Estimate.Statuses.Position))

       --  2. After the first command, each cycle gives one: the estimate is used, or the state is carried on.
       and then (if Last.Has_Driven = Yes
                 then
                   Decision.State.Has_Driven = Yes
                   and then Decision.State.Newest = Newest_After (Last, Estimate, Now)
                   and then (if Is_Lost (Last, Estimate, Now) or else Stays_Blind (Last, Stopped)
                             then Decision.Action = Carry_On
                             elsif Is_Usable (Checked (Estimate).Position)
                             then Decision.Action = Use_Estimate
                             else Decision.Action = Use_Without_Position)
                   and then Decision.State.Is_Blind = To_Flag (Decision.Action = Carry_On))

       --  3. The release of the emergency stop ends the blind time for each usable estimate whose time is not that of the
       --  newest one, also when it is before it.
       and then (if Last.Has_Driven = Yes
                   and then Last.Is_Blind /= No
                   and then Stopped = No
                   and then Is_Time (Now)
                   and then Has_Seen (Last.Newest)
                   and then To_Number (Now) >= To_Number (Last.Newest.Seen_At)
                   and then Is_Timed (Estimate)
                   and then To_Number (Estimate.Valid_At) /= To_Number (Last.Newest.Valid_At)
                   and then Is_Usable (Checked (Estimate).Heading)
                   and then Is_Usable (Checked (Estimate).Speed)
                 then Uses_Speed_And_Heading (Decision.Action))

       --  4. Before the first command, the control side waits for a usable estimate, and says what is missing.
       and then (if Last.Has_Driven /= Yes
                 then
                   (if Is_Time (Now) and then Are_Usable (Checked (Estimate))
                    then
                      Decision.Action = Use_Estimate
                      and then Decision.State.Has_Driven = Yes
                      and then Decision.State.Is_Blind = No
                      and then Decision.State.Newest = Watched (Nothing_Seen, Estimate, Now, Restarts => False)
                    else
                      Decision.State = Last
                      and then Decision.Action
                               = (if not Is_Time (Now) or else not Is_Usable (Checked (Estimate).Position)
                                  then Wait_For_Position
                                  elsif not Is_Usable (Checked (Estimate).Heading)
                                  then Wait_For_Heading
                                  else Wait_For_Speed))),
     Export,
     Convention    => C,
     External_Name => "assured_estimate_monitor_step";

   --  Whether the vehicle does not know well enough where it is, from the checked status of its position and its standard
   --  deviation [m]. A position that fixes correct is never lost. Without a fix, a position is lost past Most, and back
   --  below Slowing. Numbers that are not finite count as lost. The result is Yes or No.
   function Position_Lost
     (Was_Lost : Unsigned_64;  --  No, or it was lost in the last cycle
      Status, Deviation, Slowing, Most : Unsigned_64) return Unsigned_64
   with
     Global         => null,
     Contract_Cases =>
       (not Is_Usable_Position (Status)                                                                 =>
          Position_Lost'Result = Yes,
        Status = Aligned                                                                       =>
          Position_Lost'Result = No,
        Status = Dead_Reckoning
          and then not (Is_Finite (Deviation) and then Is_Finite (Slowing) and then Is_Finite (Most)) =>
          Position_Lost'Result = Yes,
        others                                                                                 =>
          Position_Lost'Result
          = To_Flag (To_Number (Deviation) > (if Was_Lost /= No then To_Number (Slowing) else To_Number (Most)))),
     Export,
     Convention     => C,
     External_Name  => "assured_position_lost";

end Assured.Estimate_Monitor;

with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Clock;         use Assured.Clock;
with Assured.Flags;         use Assured.Flags;
with Interfaces;            use Interfaces;

--  When an estimate of the vehicle's state can be used. The switch between two estimates and the monitor of the one in use
--  share these rules. Numbers come as their 64 raw bits, so each member can hold any bits.

package Assured.Estimates with Pure, SPARK_Mode is

   --  control::EstimateStatus.
   Initializing   : constant Unsigned_64 := 0;
   Aligned        : constant Unsigned_64 := 1;
   Dead_Reckoning : constant Unsigned_64 := 2;
   Invalid        : constant Unsigned_64 := 3;  --  each other value counts as this one

   type Raw_Statuses is record
      Position, Heading, Speed : Unsigned_64;
   end record
   with Convention => C;

   function Is_Usable (Status : Unsigned_64) return Boolean
   is (Status = Initializing or else Status = Aligned or else Status = Dead_Reckoning);

   function Are_Usable (Statuses : Raw_Statuses) return Boolean
   is (Is_Usable (Statuses.Position) and then Is_Usable (Statuses.Heading) and then Is_Usable (Statuses.Speed));

   function Are_Aligned (Statuses : Raw_Statuses) return Boolean
   is (Statuses.Position = Aligned and then Statuses.Heading = Aligned and then Statuses.Speed = Aligned);

   type Raw_Estimate is record
      Present                                                : Unsigned_64;  --  Yes, or there is no estimate
      Valid_At, X, Y, Yaw, Speed                             : Unsigned_64;
      Odom_X, Odom_Y, Odom_Yaw                               : Unsigned_64;  --  where odom lies in map
      X_Variance, Y_Variance, Covariance                     : Unsigned_64;  --  of the position
      Statuses                                               : Raw_Statuses;  --  as the producer states them
   end record
   with Convention => C;

   function Is_Timed (Estimate : Raw_Estimate) return Boolean
   is (Estimate.Present = Yes and then Is_Time (Estimate.Valid_At));

   function Is_Placed (Estimate : Raw_Estimate) return Boolean
   is (Is_Finite (Estimate.X)
       and then Is_Finite (Estimate.Y)
       and then Is_Finite (Estimate.Odom_X)
       and then Is_Finite (Estimate.Odom_Y)
       and then Is_Finite (Estimate.Odom_Yaw)
       and then Is_Finite (Estimate.X_Variance)
       and then Is_Finite (Estimate.Y_Variance)
       and then Is_Finite (Estimate.Covariance));

   --  A position that initializes has no value yet. A heading that initializes has one, and the vehicle crawls on it.
   function Is_Usable_Position (Status : Unsigned_64) return Boolean
   is (Status = Aligned or else Status = Dead_Reckoning);

   --  A quantity counts as its producer states only when its values are numbers and its time is known. Else it is invalid.
   function Checked (Estimate : Raw_Estimate) return Raw_Statuses
   is ((Position =>
          (if Is_Timed (Estimate) and then Is_Placed (Estimate) and then Is_Usable_Position (Estimate.Statuses.Position)
           then Estimate.Statuses.Position
           else Invalid),
        Heading  =>
          (if Is_Timed (Estimate) and then Is_Finite (Estimate.Yaw) and then Is_Usable (Estimate.Statuses.Heading)
           then Estimate.Statuses.Heading
           else Invalid),
        Speed    =>
          (if Is_Timed (Estimate) and then Is_Finite (Estimate.Speed) and then Is_Usable (Estimate.Statuses.Speed)
           then Estimate.Statuses.Speed
           else Invalid)));

   --  When a producer last gave a newer estimate.
   type Raw_Freshness is record
      Seen     : Unsigned_64;  --  Yes, or there was none
      Valid_At : Unsigned_64;  --  [s] of the newest estimate
      Seen_At  : Unsigned_64;  --  [s] the time of the first cycle that had it
   end record
   with Convention => C;

   Nothing_Seen : constant Raw_Freshness := (Seen => No, Valid_At => 0, Seen_At => 0);

   function Has_Seen (Freshness : Raw_Freshness) return Boolean
   is (Freshness.Seen = Yes and then Is_Time (Freshness.Valid_At) and then Is_Time (Freshness.Seen_At));

   --  The time of the estimate is before that of the newest one: one of the two is wrong.
   function Goes_Back (Last : Raw_Freshness; Estimate : Raw_Estimate) return Boolean
   is (Is_Timed (Estimate)
       and then Has_Seen (Last)
       and then To_Number (Estimate.Valid_At) < To_Number (Last.Valid_At));

   --  The estimate has a later time than the newest one. A time that goes back shows nothing new while the vehicle drives
   --  on the producer. Else (Restarts) it does, so that a producer comes back after a time that was too far ahead.
   function Is_New (Last : Raw_Freshness; Estimate : Raw_Estimate; Restarts : Boolean) return Boolean
   is (Is_Timed (Estimate)
       and then (not Has_Seen (Last) or else To_Number (Estimate.Valid_At) > To_Number (Last.Valid_At)
                or else (Restarts and then Goes_Back (Last, Estimate))));

   --  The freshness after the cycle at Now. An estimate or a cycle without a usable time shows nothing new.
   function Watched
     (Last : Raw_Freshness; Estimate : Raw_Estimate; Now : Unsigned_64; Restarts : Boolean) return Raw_Freshness
   is (if Estimate.Present /= Yes then Nothing_Seen
       elsif Is_Time (Now) and then Is_New (Last, Estimate, Restarts)
       then (Seen => Yes, Valid_At => Estimate.Valid_At, Seen_At => Now)
       else Last);

   --  [s] Since the producer last gave a newer estimate.
   function Age (Freshness : Raw_Freshness; Now : Unsigned_64) return Long_Float
   is (To_Number (Now) - To_Number (Freshness.Seen_At))
   with Pre => Has_Seen (Freshness) and then Is_Time (Now);

end Assured.Estimates;

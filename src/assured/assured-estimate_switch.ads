with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Clock;         use Assured.Clock;
with Assured.Estimates;     use Assured.Estimates;
with Assured.Flags;         use Assured.Flags;
with Interfaces;            use Interfaces;

--  Which of two estimates the control side gets: that of the navigation filter of the vehicle, or that of its backup.
--  control/estimate_switch.hpp describes what it does.

package Assured.Estimate_Switch with Pure, SPARK_Mode is

   type Raw_State is record
      Filter, Backup : Raw_Freshness;
      Uses_Backup    : Unsigned_64;  --  Yes, or the filter is in use
      Has_Given      : Unsigned_64;  --  Yes once the control side got a usable estimate
      Gives          : Unsigned_64;  --  Yes when it gets a usable one in this cycle
   end record
   with Convention => C;

   type Raw_Limits is record
      Silence    : Unsigned_64;  --  [s]
      Rest_Speed : Unsigned_64;  --  [m/s]
   end record
   with Convention => C;

   Time_Tolerance : constant := 1.0E-9;  --  [s]

   function Are_Usable (Limits : Raw_Limits) return Boolean
   is (Is_Time (Limits.Silence) and then Is_Finite (Limits.Rest_Speed));

   --  The producer gave a newer estimate within the silence. Without usable limits or a usable time, none did.
   function Speaks (Freshness : Raw_Freshness; Now : Unsigned_64; Limits : Raw_Limits) return Boolean
   is (Are_Usable (Limits)
       and then Is_Time (Now)
       and then Has_Seen (Freshness)
       and then Age (Freshness, Now) < To_Number (Limits.Silence) - Time_Tolerance);

   --  Each function below gets the state after the cycle watched both producers.

   function Filter_Works
     (Watch : Raw_State; Filter : Raw_Estimate; Now : Unsigned_64; Limits : Raw_Limits) return Boolean
   is (Speaks (Watch.Filter, Now, Limits) and then Are_Usable (Checked (Filter)));

   --  The estimates of the backup can arrive later. When both fall silent together, its last ones still come in, and they
   --  do not show that it works. A filter whose time went back is not silent: it fails alone.
   function Backup_Outlasts_Filter
     (Watch : Raw_State; Filter : Raw_Estimate; Now : Unsigned_64; Limits : Raw_Limits) return Boolean
   is (Speaks (Watch.Filter, Now, Limits)
       or else not Has_Seen (Watch.Filter)
       or else Goes_Back (Watch.Filter, Filter)
       or else (Has_Seen (Watch.Backup)
                and then To_Number (Watch.Backup.Valid_At)
                         > To_Number (Watch.Filter.Valid_At) + 0.5 * To_Number (Limits.Silence)))
   with Pre => Are_Usable (Limits);

   function Backup_Works
     (Watch : Raw_State; Filter, Backup : Raw_Estimate; Now : Unsigned_64; Limits : Raw_Limits) return Boolean
   is (Speaks (Watch.Backup, Now, Limits)
       and then Are_Aligned (Checked (Backup))
       and then Backup_Outlasts_Filter (Watch, Filter, Now, Limits));

   --  The estimate says that the vehicle stands.
   function Stands (Estimate : Raw_Estimate; Limits : Raw_Limits) return Boolean
   is (Are_Usable (Limits)
       and then Estimate.Present = Yes
       and then Is_Finite (Estimate.Speed)
       and then abs To_Number (Estimate.Speed) < To_Number (Limits.Rest_Speed));

   --  The backup says that the vehicle moves. One that is silent or has no usable speed says nothing.
   function Backup_Moves
     (Watch : Raw_State; Backup : Raw_Estimate; Now : Unsigned_64; Limits : Raw_Limits) return Boolean
   is (Speaks (Watch.Backup, Now, Limits)
       and then Is_Usable (Checked (Backup).Speed)
       and then not Stands (Backup, Limits));

   --  The estimate that the control side gets has a usable position, heading and speed.
   function Gives_Usable (Uses_Backup : Unsigned_64; Filter, Backup : Raw_Estimate) return Boolean
   is (Are_Usable (Checked (if Uses_Backup = Yes then Backup else Filter)));

   procedure Step
     (Last           : Raw_State;
      Filter, Backup : Raw_Estimate;
      Now            : Unsigned_64;
      Limits         : Raw_Limits;
      Next           : out Raw_State)
   with
     Global        => null,
     Post          =>
       --  The producer that is not in use can restart its time.
       Next.Filter = Watched (Last.Filter, Filter, Now, Restarts => Last.Uses_Backup = Yes)
       and then Next.Backup = Watched (Last.Backup, Backup, Now, Restarts => Last.Uses_Backup /= Yes)
       and then (Next.Uses_Backup = No or else Next.Uses_Backup = Yes)

       --  1. The backup takes over exactly when the filter fails and the backup works. Before the first usable estimate the
       --  filter starts, and that is no failure.
       and then (if Last.Uses_Backup /= Yes
                 then
                   (Next.Uses_Backup = Yes)
                   = (Last.Has_Given = Yes
                      and then not Filter_Works (Next, Filter, Now, Limits)
                      and then Backup_Works (Next, Filter, Backup, Now, Limits)))

       --  2. The filter takes over again exactly when it works and says that the vehicle stands, and the backup does not say
       --  that it moves.
       and then (if Last.Uses_Backup = Yes
                 then
                   (Next.Uses_Backup = No)
                   = (Filter_Works (Next, Filter, Now, Limits)
                      and then Stands (Filter, Limits)
                      and then not Backup_Moves (Next, Backup, Now, Limits)))

       --  3. A switch never goes to an estimate that is not usable.
       and then (if (Next.Uses_Backup = Yes) /= (Last.Uses_Backup = Yes)
                 then Gives_Usable (Next.Uses_Backup, Filter, Backup))

       --  4. While the filter works, it stays in use.
       and then (if Last.Uses_Backup /= Yes and then Filter_Works (Next, Filter, Now, Limits)
                 then Next.Uses_Backup = No)

       and then Next.Gives = To_Flag (Gives_Usable (Next.Uses_Backup, Filter, Backup))
       and then Next.Has_Given = To_Flag (Last.Has_Given = Yes or else Next.Gives = Yes),
     Export,
     Convention    => C,
     External_Name => "assured_estimate_switch_step";

end Assured.Estimate_Switch;

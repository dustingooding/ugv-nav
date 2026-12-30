package body Assured.Estimate_Switch with SPARK_Mode is

   procedure Step
     (Last           : Raw_State;
      Filter, Backup : Raw_Estimate;
      Now            : Unsigned_64;
      Limits         : Raw_Limits;
      Next           : out Raw_State) is
   begin
      Next :=
        (Filter      => Watched (Last.Filter, Filter, Now, Restarts => Last.Uses_Backup = Yes),
         Backup      => Watched (Last.Backup, Backup, Now, Restarts => Last.Uses_Backup /= Yes),
         Uses_Backup => To_Flag (Last.Uses_Backup = Yes),
         Has_Given   => Last.Has_Given,
         Gives       => No);

      if Next.Uses_Backup = Yes then
         if Filter_Works (Next, Filter, Now, Limits)
           and then Stands (Filter, Limits)
           and then not Backup_Moves (Next, Backup, Now, Limits)
         then
            Next.Uses_Backup := No;
         end if;
      elsif Last.Has_Given = Yes
        and then not Filter_Works (Next, Filter, Now, Limits)
        and then Backup_Works (Next, Filter, Backup, Now, Limits)
      then
         Next.Uses_Backup := Yes;
      end if;

      Next.Gives := To_Flag (Gives_Usable (Next.Uses_Backup, Filter, Backup));
      Next.Has_Given := To_Flag (Last.Has_Given = Yes or else Next.Gives = Yes);
   end Step;

end Assured.Estimate_Switch;

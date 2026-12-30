package body Assured.Estimate_Monitor with SPARK_Mode is

   procedure Step
     (Last     : Raw_State;
      Estimate : Raw_Estimate;
      Now      : Unsigned_64;
      Stopped  : Unsigned_64;
      Decision : out Raw_Decision)
   is
      Statuses : constant Raw_Statuses := Checked (Estimate);
   begin
      Decision := (State => Last, Statuses => Statuses, Action => Wait_For_Position);

      if Last.Has_Driven = Yes then
         Decision.State.Newest := Newest_After (Last, Estimate, Now);
         if Is_Lost (Last, Estimate, Now) or else Stays_Blind (Last, Stopped) then
            Decision.Action := Carry_On;
         elsif Is_Usable (Statuses.Position) then
            Decision.Action := Use_Estimate;
         else
            Decision.Action := Use_Without_Position;
         end if;
         Decision.State.Is_Blind := To_Flag (Decision.Action = Carry_On);
      elsif not Is_Time (Now) or else not Is_Usable (Statuses.Position) then
         Decision.Action := Wait_For_Position;
      elsif not Is_Usable (Statuses.Heading) then
         Decision.Action := Wait_For_Heading;
      elsif not Is_Usable (Statuses.Speed) then
         Decision.Action := Wait_For_Speed;
      else
         Decision.Action := Use_Estimate;
         Decision.State :=
           (Newest => Watched (Nothing_Seen, Estimate, Now, Restarts => False), Has_Driven => Yes, Is_Blind => No);
      end if;
   end Step;

   function Position_Lost
     (Was_Lost : Unsigned_64;
      Status, Deviation, Slowing, Most : Unsigned_64) return Unsigned_64 is
   begin
      if not Is_Usable_Position (Status) then
         return Yes;
      elsif Status /= Dead_Reckoning then
         return No;
      elsif not (Is_Finite (Deviation) and then Is_Finite (Slowing) and then Is_Finite (Most)) then
         return Yes;
      elsif Was_Lost /= No then
         return To_Flag (To_Number (Deviation) > To_Number (Slowing));
      else
         return To_Flag (To_Number (Deviation) > To_Number (Most));
      end if;
   end Position_Lost;

end Assured.Estimate_Monitor;

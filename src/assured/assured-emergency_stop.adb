package body Assured.Emergency_Stop with SPARK_Mode is

   function Sound (State : Raw_State) return Raw_State
   is ((State with delta Gear => Gear_Of (State), Latched => To_Flag (Is_Latched (State))));

   procedure Engage (Last : Raw_State; Cause : Unsigned_64; Next : out Raw_State) is
   begin
      Next := Sound (Last);
      if not Is_Latched (Last) then
         Next.Cause := Cause;
      end if;
      Next.Latched := Yes;
      Next.Gear := Park;
   end Engage;

   procedure Release (Last : Raw_State; Next : out Raw_State) is
   begin
      Next := Sound (Last);
      Next.Latched := No;
      Next.Failing := No;
   end Release;

   procedure Request_Gear (Last : Raw_State; Gear : Unsigned_64; Next : out Raw_State) is
   begin
      Next := Sound (Last);
      Next.Gear := (if Gear = Drive and then not Is_Latched (Last) then Drive else Park);
   end Request_Gear;

   procedure Report_Solve
     (Last : Raw_State; Measured_At, Usable, Failure_Time : Unsigned_64; Next : out Raw_State)
   is
      Since : constant Unsigned_64 := Failures_Start (Last, Measured_At);
   begin
      if Usable = Yes then
         Next := Sound (Last);
         Next.Failing := No;
         return;
      end if;

      if Fails_Too_Long (Since, Measured_At, Failure_Time) then
         Engage (Last, Solver_Failures, Next);
      else
         Next := Sound (Last);
      end if;
      Next.Failing := Yes;
      Next.Failing_Since := Since;
   end Report_Solve;

end Assured.Emergency_Stop;

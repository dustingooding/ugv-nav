package body Assured.Direct_Gate with SPARK_Mode is

   function Limited_Turn
     (Wanted : Long_Float; Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is
      Last_Turn   : constant Signed_Magnitude := To_Number (Last.Turn);
      Most_Change : constant Long_Float := Most_Turn_Change (Last, Input, Limits);
      Low         : constant Long_Float := Last_Turn - Most_Change;
      High        : constant Long_Float := Last_Turn + Most_Change;
   begin
      return Bounded_Twice (Wanted, Last_Turn, Low, High, To_Number (Limits.Most_Turn));
   end Limited_Turn;

   procedure Step (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits; Next : out Gate_State) is
      Full : constant Magnitude := Full_Braking (Limits);
      Now  : constant Seconds :=
        (if Is_Time (Input.Now) then To_Number (Input.Now)
         elsif Last.Mode /= Waiting and then Is_Guided (Last, Limits) and then Is_Time (Last.Time)
         then To_Number (Last.Time)
         else 0.0);
   begin
      Next :=
        (Acceleration  => -Full,
         Turn          => 0.0,
         Planned_Speed => 0.0,
         Least_Braking => Full,
         Time          => Now,
         Mode          => Stopping);
      if not Is_Guided (Last, Limits) then
         return;
      end if;

      if Drives (Last, Input, Limits) then
         Next.Mode := Passing;
         Next.Acceleration :=
           Bounded_To (To_Number (Input.Acceleration), -Full, To_Number (Limits.Most_Drive));
         Next.Turn :=
           (if Last.Mode = Waiting
            then Bounded_To (To_Number (Input.Turn), -To_Number (Limits.Most_Turn), To_Number (Limits.Most_Turn))
            else Limited_Turn (To_Number (Input.Turn), Last, Input, Limits));
         Next.Planned_Speed := Start_Speed (Last, Input, Limits, Next.Acceleration);
         Next.Least_Braking := 0.0;
      elsif Last.Mode /= Waiting then
         Next.Planned_Speed := Ramp (Last, Input, Limits);
         Next.Least_Braking := Least_Braking_Of_Stop (Last, Limits);
         Next.Acceleration := -Braking_Of_Stop (Input, Limits, Next.Planned_Speed, Next.Least_Braking);
         if Is_Valid (Input, Limits) then
            Next.Acceleration :=
              Long_Float'Max (-Full, Long_Float'Min (Next.Acceleration, To_Number (Input.Acceleration)));
         end if;
         Next.Turn := Limited_Turn (0.0, Last, Input, Limits);
      end if;
   end Step;

end Assured.Direct_Gate;

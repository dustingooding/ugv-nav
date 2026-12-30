package body Assured.Command_Gate with SPARK_Mode is

   --  Bounded_To twice: to a window around Last, then to a range around zero. Its contract has numbers only, which makes
   --  the proof quick.
   function Bounded_Twice (Wanted, Last, Low, High : Long_Float; Most : Magnitude) return Long_Float
   is (Bounded_To (Bounded_To (Wanted, Low, High), -Most, Most))
   with
     Pre  => Low <= Last and then Last <= High,
     Post =>
       Bounded_Twice'Result in -Most .. Most
       and then (if Last in -Most .. Most then Bounded_Twice'Result in Low .. High)
       and then (if Wanted in Low .. High and then Wanted in -Most .. Most then Bounded_Twice'Result = Wanted);

   function Limited_Yaw_Rate
     (Wanted : Long_Float; Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits) return Long_Float
   is
      Last_Rate   : constant Signed_Magnitude := To_Number (Last.Yaw_Rate);
      Most_Change : constant Long_Float := Most_Turn_Change (Last, Input, Limits);
      Low         : constant Long_Float := Last_Rate - Most_Change;
      High        : constant Long_Float := Last_Rate + Most_Change;
   begin
      return Bounded_Twice (Wanted, Last_Rate, Low, High, To_Number (Limits.Most_Yaw_Rate));
   end Limited_Yaw_Rate;

   procedure Step (Last : Raw_State; Input : Raw_Input; Limits : Raw_Limits; Next : out Gate_State) is
      Now : constant Seconds :=
        (if Is_Time (Input.Now) then To_Number (Input.Now)
         elsif Last.Mode /= Waiting and then Is_Guided (Last, Limits) and then Is_Time (Last.Time)
         then To_Number (Last.Time)
         else 0.0);
   begin
      Next := (Speed => 0.0, Yaw_Rate => 0.0, Time => Now, Mode => Stopping);
      if not Is_Guided (Last, Limits) then
         return;
      end if;

      if Drives (Last, Input, Limits) then
         Next.Mode := Passing;
         Next.Speed := Bounded_To (To_Number (Input.Speed), 0.0, To_Number (Limits.Most_Speed));
         Next.Yaw_Rate :=
           (if Last.Mode = Waiting
            then
              Bounded_To
                (To_Number (Input.Yaw_Rate), -To_Number (Limits.Most_Yaw_Rate), To_Number (Limits.Most_Yaw_Rate))
            else Limited_Yaw_Rate (To_Number (Input.Yaw_Rate), Last, Input, Limits));
      elsif Last.Mode /= Waiting then
         Next.Speed := Stop_Speed (Last, Input, Limits);
         Next.Yaw_Rate :=
           Limited_Yaw_Rate
             (Yaw_Rate_Of_Same_Curvature (Next.Speed, To_Number (Last.Speed), To_Number (Last.Yaw_Rate)),
              Last,
              Input,
              Limits);
      end if;
   end Step;

end Assured.Command_Gate;

package body Assured.Command_Gate with SPARK_Mode is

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
         Next.Speed := Bounded_To (To_Number (Input.Speed), Lowest_Speed (Last, Limits), Highest_Speed (Last, Limits));
         Next.Yaw_Rate :=
           (if Last.Mode = Waiting
            then
              Bounded_To
                (To_Number (Input.Yaw_Rate), -To_Number (Limits.Most_Yaw_Rate), To_Number (Limits.Most_Yaw_Rate))
            else Limited_Yaw_Rate (To_Number (Input.Yaw_Rate), Last, Input, Limits));
      elsif Last.Mode /= Waiting then
         Next.Speed := Stop_Speed (Last, Input, Limits);
         if To_Number (Last.Speed) < 0.0 then
            Next.Speed := -Next.Speed;
         end if;
         Next.Yaw_Rate :=
           Limited_Yaw_Rate
             (Yaw_Rate_Of_Same_Curvature (abs Next.Speed, abs To_Number (Last.Speed), To_Number (Last.Yaw_Rate)),
              Last,
              Input,
              Limits);
      end if;
   end Step;

end Assured.Command_Gate;

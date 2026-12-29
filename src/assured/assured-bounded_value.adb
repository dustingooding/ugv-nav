package body Assured.Bounded_Value with SPARK_Mode is

   function Bounded (Value_Bits, Lower_Bits, Upper_Bits : Unsigned_64) return Long_Float is
   begin
      if not Is_Finite (Value_Bits) or else not Are_Usable (Lower_Bits, Upper_Bits) then
         return 0.0;
      end if;

      declare
         Value : constant Long_Float := To_Number (Value_Bits);
         Lower : constant Long_Float := To_Number (Lower_Bits);
         Upper : constant Long_Float := To_Number (Upper_Bits);
      begin
         if Value < Lower then
            return Lower;
         elsif Value > Upper then
            return Upper;
         else
            return Value;
         end if;
      end;
   end Bounded;

end Assured.Bounded_Value;

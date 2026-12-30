with Assured.Bounded_Value; use Assured.Bounded_Value;
with Interfaces;            use Interfaces;

--  The times that the proven parts calculate with.

package Assured.Clock with Pure, SPARK_Mode is

   Largest_Time : constant := 1.0E12;  --  [s]

   subtype Seconds is Long_Float range -Largest_Time .. Largest_Time;

   function Is_Time (Bits : Unsigned_64) return Boolean
   is (Is_Finite (Bits) and then To_Number (Bits) in Seconds);

end Assured.Clock;

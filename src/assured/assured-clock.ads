with Assured.Bounded_Value; use Assured.Bounded_Value;
with Assured.Magnitudes;    use Assured.Magnitudes;
with Interfaces;            use Interfaces;

--  The times that the proven parts calculate with.

package Assured.Clock with Pure, SPARK_Mode is

   Largest_Time : constant := 1.0E12;  --  [s]

   subtype Seconds is Long_Float range -Largest_Time .. Largest_Time;

   function Is_Time (Bits : Unsigned_64) return Boolean
   is (Is_Finite (Bits) and then To_Number (Bits) in Seconds);

   --  Time is at most Timeout before Now, and not after it.
   function Is_Recent (Time, Now, Timeout : Unsigned_64) return Boolean
   is (Is_Time (Now)
       and then Is_Time (Time)
       and then To_Number (Now) - To_Number (Time) in 0.0 .. To_Number (Timeout))
   with Pre => Is_Magnitude (Timeout);

   function Moves_Forward (Last, Now : Unsigned_64) return Boolean
   is (Is_Time (Now) and then Is_Time (Last) and then To_Number (Now) > To_Number (Last));

   --  [s] From Last to Now, at most Longest. Without a usable clock, the stated Period.
   function Elapsed_Since (Last, Now, Longest, Period : Unsigned_64) return Magnitude
   is (if Moves_Forward (Last, Now)
       then Long_Float'Min (To_Number (Now) - To_Number (Last), To_Number (Longest))
       else To_Number (Period))
   with Pre => Is_Magnitude (Longest) and then Is_Magnitude (Period);

end Assured.Clock;

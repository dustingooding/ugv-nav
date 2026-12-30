with Assured.Bounded_Value; use Assured.Bounded_Value;
with Interfaces;            use Interfaces;

--  The numbers that the command gates calculate with, and how a gate limits a number and its change.

package Assured.Magnitudes with Pure, SPARK_Mode is

   Largest_Magnitude : constant := 1.0E6;

   subtype Magnitude is Long_Float range 0.0 .. Largest_Magnitude;
   subtype Signed_Magnitude is Long_Float range -Largest_Magnitude .. Largest_Magnitude;

   function Is_Magnitude (Bits : Unsigned_64) return Boolean
   is (Is_Finite (Bits) and then To_Number (Bits) in Magnitude);

   function Is_Above_Zero (Bits : Unsigned_64) return Boolean
   is (Is_Magnitude (Bits) and then To_Number (Bits) > 0.0);

   function Is_Signed_Magnitude (Bits : Unsigned_64) return Boolean
   is (Is_Finite (Bits) and then To_Number (Bits) in Signed_Magnitude);

   function Bounded_To (Value, Low, High : Long_Float) return Long_Float
   is (Long_Float'Min (Long_Float'Max (Value, Low), High))
   with
     Pre  => Low <= High,
     Post =>
       Bounded_To'Result in Low .. High and then (if Value in Low .. High then Bounded_To'Result = Value);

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

end Assured.Magnitudes;

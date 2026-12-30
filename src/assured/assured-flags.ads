with Interfaces; use Interfaces;

--  Yes or no, as C++ gives it. A flag can hold any bits, so each use says what a value that is neither of them counts as.

package Assured.Flags with Pure, SPARK_Mode is

   No  : constant Unsigned_64 := 0;
   Yes : constant Unsigned_64 := 1;

   function To_Flag (Value : Boolean) return Unsigned_64 is (if Value then Yes else No);

end Assured.Flags;

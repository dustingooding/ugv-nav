with Ada.Unchecked_Conversion;
with Interfaces; use Interfaces;

--  Puts a number from C++ within limits. The number comes as its 64 raw bits, because a double from C++ can be a NaN or an
--  infinity, and SPARK assumes that each floating-point object holds a finite number.

package Assured.Bounded_Value with Pure, SPARK_Mode is

   --  GNATprove makes sure that nothing reads the result before a check with 'Valid.
   function Reinterpret is new Ada.Unchecked_Conversion (Unsigned_64, Long_Float)
   with Potentially_Invalid;

   --  'Valid is false for an infinity and for a NaN.
   function Is_Finite (Bits : Unsigned_64) return Boolean is (Reinterpret (Bits)'Valid);

   function To_Number (Bits : Unsigned_64) return Long_Float is (Reinterpret (Bits))
   with Pre => Is_Finite (Bits);

   --  Zero is between usable limits, so it is always an allowed result.
   function Are_Usable (Lower_Bits, Upper_Bits : Unsigned_64) return Boolean is
     (Is_Finite (Lower_Bits)
      and then Is_Finite (Upper_Bits)
      and then To_Number (Lower_Bits) <= 0.0
      and then To_Number (Upper_Bits) >= 0.0);

   function Bounded (Value_Bits, Lower_Bits, Upper_Bits : Unsigned_64) return Long_Float
   with
     Global         => null,
     Contract_Cases =>
       (not Is_Finite (Value_Bits) or else not Are_Usable (Lower_Bits, Upper_Bits) =>
          Bounded'Result = 0.0,
        others                                                                     =>
          Bounded'Result
          = Long_Float'Min (Long_Float'Max (To_Number (Value_Bits), To_Number (Lower_Bits)), To_Number (Upper_Bits))),
     Export,
     Convention     => C,
     External_Name  => "assured_bounded_value";

end Assured.Bounded_Value;

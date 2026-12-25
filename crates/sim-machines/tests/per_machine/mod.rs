//! `per_machine!(check)`: the test `check` (a function of a machine's entry) as one test per registered machine, in a
//! module of its name, so that each runs alone, within a minute, and says which machine it is.

macro_rules! per_machine {
    ($check:ident) => {
        per_machine!($check: machine_00 0, machine_01 1, machine_02 2, machine_03 3, machine_04 4, machine_05 5,
            machine_06 6, machine_07 7, machine_08 8, machine_09 9, machine_10 10, machine_11 11, machine_12 12,
            machine_13 13, machine_14 14, machine_15 15, machine_16 16, machine_17 17, machine_18 18, machine_19 19,
            machine_20 20, machine_21 21, machine_22 22, machine_23 23, machine_24 24, machine_25 25, machine_26 26,
            machine_27 27, machine_28 28, machine_29 29, machine_30 30, machine_31 31, machine_32 32, machine_33 33,
            machine_34 34, machine_35 35, machine_36 36);
    };
    ($check:ident: $($test:ident $place:literal),*) => {
        mod $check {
            #[test]
            fn every_machine_has_its_test() {
                assert_eq!(sim_machines::MACHINES.len(), [$($place),*].len(), "a `machine_NN` in `per_machine!`");
            }
            $(
                #[test]
                fn $test() {
                    println!("{}", sim_machines::MACHINES[$place].id);
                    super::$check(sim_machines::MACHINES[$place]);
                }
            )*
        }
    };
}

//! Every CPU model in the tree advertises only instruction-set extensions the
//! interpreter implements (`femu_x86::isa`).

use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::psp_boot::Am4Cpu;
use femu_amd::smn::AmdSoc;
use femu_amd::{am4, phoenix, sp3, venice, zeppelin};
use femu_intel::{merom, model_206ax, yonah};
use femu_pc::CpuModel;

fn models() -> Vec<(String, CpuModel)> {
    let four = CoreCount::new(4).unwrap();
    let mut models = vec![
        ("yonah t2400".into(), yonah::t2400()),
        ("merom t7300".into(), merom::t7300()),
        ("sandy bridge i5-2540m".into(), model_206ax::i5_2540m()),
        (
            "coreboot test model".into(),
            femu_pc::coreboot::test_cpu_model(),
        ),
    ];
    for sockets in [SocketCount::One, SocketCount::Two] {
        models.push((
            format!("zeppelin {sockets:?}P"),
            zeppelin::naples_with_sockets(sockets, four),
        ));
        models.push((
            format!("rome {sockets:?}P"),
            sp3::epyc_7502p_with_sockets(sockets, four),
        ));
        models.push((
            format!("milan {sockets:?}P"),
            sp3::epyc_7543p_with_sockets(sockets, four),
        ));
        for soc in [AmdSoc::Phoenix, AmdSoc::Siena, AmdSoc::Genoa, AmdSoc::Turin] {
            models.push((
                format!("{soc:?} {sockets:?}P"),
                phoenix::cpu_model_for_sockets(soc, sockets, four),
            ));
        }
        models.push((
            format!("venice {sockets:?}P"),
            venice::venice_cpu_with_sockets(sockets, 4),
        ));
    }
    models.push((
        "zeppelin epyc 3151".into(),
        zeppelin::epyc_3151_with_cores(four),
    ));
    for cpu in [
        Am4Cpu::Summit,
        Am4Cpu::Pinnacle,
        Am4Cpu::Raven,
        Am4Cpu::Picasso,
        Am4Cpu::Matisse,
        Am4Cpu::Renoir,
        Am4Cpu::Vermeer,
        Am4Cpu::Cezanne,
    ] {
        models.push((format!("am4 {cpu:?}"), am4::am4_cpu(cpu, four)));
    }
    models
}

#[test]
fn advertise_only_implemented_extensions() {
    let failures: Vec<String> = models()
        .into_iter()
        .filter_map(|(name, model)| {
            let missing = model.unimplemented_extensions();
            (!missing.is_empty()).then(|| format!("{name}: {missing:?}"))
        })
        .collect();
    assert!(
        failures.is_empty(),
        "CPUID advertises extensions the interpreter does not implement; \
         implement them or clear the flags:\n{}",
        failures.join("\n")
    );
}

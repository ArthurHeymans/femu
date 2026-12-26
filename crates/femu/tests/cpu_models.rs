//! Every CPU model in the tree advertises only instruction-set extensions the
//! interpreter implements, with their prerequisites and a leaf 0xd that
//! matches them (`femu_x86::isa::mismatches`).

use femu_amd::am4_topology::Am4Topology;
use femu_amd::fabric::{CoreCount, SocketCount};
use femu_amd::psp_boot::Am4Cpu;
use femu_amd::smn::AmdSoc;
use femu_amd::{am4, phoenix, sp3, venice, zeppelin};
use femu_intel::{merom, model_206ax, model_306fx, yonah};
use femu_pc::CpuModel;
use femu_x86::isa::PerfCounters;

fn models() -> Vec<(String, CpuModel)> {
    let four = CoreCount::new(4).unwrap();
    let mut models = vec![
        ("yonah t2400".into(), yonah::t2400()),
        ("merom t7300".into(), merom::t7300()),
        ("sandy bridge i5-2540m".into(), model_206ax::i5_2540m()),
        ("haswell-ep e5-2620 v3".into(), model_306fx::e5_2620_v3(6)),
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
        Am4Cpu::Vermeer5950X,
        Am4Cpu::Cezanne,
    ] {
        for smt in [false, true] {
            let topology = Am4Topology::new(cpu, 4, smt).unwrap();
            models.push((
                format!("am4 {topology:?}"),
                am4::am4_cpu(topology, Default::default()),
            ));
        }
    }
    models
}

#[test]
fn cpuid_matches_the_interpreter() {
    let failures: Vec<String> = models()
        .into_iter()
        .filter_map(|(name, model)| {
            let mismatches = model.cpuid_mismatches();
            (!mismatches.is_empty()).then(|| format!("{name}: {mismatches:?}"))
        })
        .collect();
    assert!(
        failures.is_empty(),
        "CPUID disagrees with the interpreter or itself; implement the \
         extensions or clear the flags:\n{}",
        failures.join("\n")
    );
}

/// RDPMC faults past the counters that each processor's CPUID reports.
#[test]
fn rdpmc_reaches_the_counters_cpuid_reports() {
    const FIXED: u32 = 1 << 30;
    let msr = |model: &CpuModel, selector| {
        let topology = model.topologies()[0];
        let cpuid = |leaf, subleaf| (model.cpuid)(leaf, subleaf, topology);
        PerfCounters::from_cpuid(model.vendor, cpuid).msr(selector)
    };
    // Version 1: two counters, none fixed.
    let yonah = yonah::t2400();
    assert_eq!(
        [1, 2, FIXED].map(|n| msr(&yonah, n)),
        [Some(0xc2), None, None]
    );
    // Version 2, with a zero where the three fixed counters belong.
    let merom = merom::t7300();
    let selectors = [2, FIXED + 2, FIXED + 3];
    assert_eq!(selectors.map(|n| msr(&merom, n)), [None, Some(0x30b), None]);
    let haswell = model_306fx::e5_2620_v3(1);
    let selectors = [3, 4, FIXED + 2, FIXED + 3];
    let msrs = [Some(0xc4), None, Some(0x30b), None];
    assert_eq!(selectors.map(|n| msr(&haswell, n)), msrs);
    // Core, data fabric and L3 counters.
    let rome = sp3::epyc_7502p_with_sockets(SocketCount::One, CoreCount::ONE);
    let msrs = [
        Some(0xc001_020b),
        Some(0xc001_0241),
        Some(0xc001_023b),
        None,
    ];
    assert_eq!([5, 6, 15, 16].map(|n| msr(&rome, n)), msrs);
    // Genoa has twelve more fabric counters after those of the L3.
    let genoa = phoenix::cpu_model_for(AmdSoc::Genoa, CoreCount::ONE);
    let msrs = [
        Some(0xc001_0247),
        Some(0xc001_0249),
        Some(0xc001_025f),
        None,
    ];
    assert_eq!([9, 16, 27, 28].map(|n| msr(&genoa, n)), msrs);
}

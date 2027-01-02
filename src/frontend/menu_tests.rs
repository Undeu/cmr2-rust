use super::*;

    #[test]
    fn stage_selection_lists_only_numbers_for_every_country() {
        let text = Strings {
            menu: Vec::new(),
            race: Vec::new(),
            service: Vec::new(),
            credits: String::new(),
        };
        let settings = Settings::default();
        for (country, &(_, count)) in COUNTRIES.iter().enumerate() {
            let selection = Selection {
                country,
                ..Selection::default()
            };
            let stages = rows(Page::Stage, &text, &settings, &selection);
            assert_eq!(stages.len(), count + 1);
            for (i, row) in stages[..count].iter().enumerate() {
                assert_eq!(row.label, format!("{:02}", i + 1));
                assert!(matches!(row.action, Some(Action::Stage(index)) if index == i));
            }
            assert!(matches!(stages[count].action, Some(Action::RandomStage)));
        }
    }

    #[test]
    fn starts_supported_cars_from_the_finland_service() {
        let text = Strings {
            menu: vec![String::new(); 0x40],
            race: Vec::new(),
            service: Vec::new(),
            credits: String::new(),
        };
        for (car, id) in [
            (0, Some("focus")),
            (1, Some("focus99")),
            (2, Some("lancer")),
            (4, Some("impreza")),
            (5, None),
            (8, Some("sierra")),
            (9, Some("mini")),
            (10, Some("metro")),
            (11, Some("stratos")),
            (12, Some("205")),
            (13, Some("puma")),
            (14, Some("escort")),
        ] {
            let mut selection = Selection {
                car,
                ..Selection::default()
            };
            let available = true;
            assert_eq!(
                selection.vehicle_package(),
                if available { id } else { None }
            );
            for mode in [0x0d, 0x0f, 0x10] {
                selection.mode = mode;
                assert_eq!(selection.playable(), available);
                let start = rows(Page::ServiceStart, &text, &Settings::default(), &selection);
                assert_eq!(matches!(start[0].action, Some(Action::Drive)), available);
            }
            for stage in 1..10 {
                selection.stage = stage;
                assert!(selection.playable());
            }
            selection.stage = 10;
            assert!(!selection.playable());
        }
        assert!(
            !Selection {
                car: 7,
                ..Selection::default()
            }
            .playable()
        );
    }

    #[test]
    fn single_rally_chains_finland_stages_1_to_4_and_tracks_cumulative_time() {
        let mut selection = Selection {
            country: 0,
            stage: 0,
            mode: 0x0d,
            ..Selection::default()
        };
        assert!(selection.is_single_rally());
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        assert!(selection.playable());
        assert_eq!(selection.drive_stage(0), Some(DriveStage::FINLAND));
        assert_eq!(selection.drive_stage(1), Some(DriveStage::new(crate::drive::RallyCountry::Finland, 2)));
        assert_eq!(selection.drive_stage(2), Some(DriveStage::new(crate::drive::RallyCountry::Finland, 3)));
        assert_eq!(selection.drive_stage(3), Some(DriveStage::new(crate::drive::RallyCountry::Finland, 4)));
        assert_eq!(selection.next_rally_stage(), Some(1));

        selection.stage = 1;
        assert!(selection.playable());
        assert_eq!(selection.next_rally_stage(), Some(2));

        selection.stage = 2;
        assert!(selection.playable());
        assert_eq!(selection.next_rally_stage(), Some(3));

        selection.stage = 3;
        assert!(selection.playable());
        assert_eq!(selection.next_rally_stage(), None);

        selection.stage = 4;
        assert!(!selection.playable());

        // Greece supports Single Rally across all three difficulties (4 / 8 / 11 stages).
        let mut greece_rally = Selection {
            country: 1,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        assert_eq!(greece_rally.rally_stages(), &[0, 1, 2, 3]);
        assert!(greece_rally.playable());
        greece_rally.difficulty = 1;
        assert_eq!(greece_rally.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        greece_rally.difficulty = 2;
        assert_eq!(
            greece_rally.rally_stages(),
            &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
        );
        for (i, expected) in [
            DriveStage::GREECE,
            DriveStage::new(crate::drive::RallyCountry::Greece, 2),
            DriveStage::new(crate::drive::RallyCountry::Greece, 3),
            DriveStage::new(crate::drive::RallyCountry::Greece, 4),
            DriveStage::new(crate::drive::RallyCountry::Greece, 5),
            DriveStage::new(crate::drive::RallyCountry::Greece, 6),
            DriveStage::new(crate::drive::RallyCountry::Greece, 7),
            DriveStage::new(crate::drive::RallyCountry::Greece, 8),
            DriveStage::new(crate::drive::RallyCountry::Greece, 9),
            DriveStage::new(crate::drive::RallyCountry::Greece, 10),
            DriveStage::new(crate::drive::RallyCountry::Greece, 11),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(greece_rally.drive_stage(i), Some(expected));
        }

        // France supports Single Rally across all three difficulties (4 / 8 / 10 stages).
        let mut france_rally = Selection {
            country: 2,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        assert_eq!(france_rally.rally_stages(), &[0, 1, 2, 3]);
        assert!(france_rally.playable());
        france_rally.difficulty = 1;
        assert_eq!(france_rally.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        france_rally.difficulty = 2;
        assert_eq!(france_rally.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);

        // UK supports Single Rally across all three difficulties (4 / 8 / 11 stages).
        let mut uk_rally = Selection {
            country: 7,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        assert_eq!(uk_rally.rally_stages(), &[0, 1, 2, 3]);
        assert!(uk_rally.playable());
        uk_rally.difficulty = 1;
        assert_eq!(uk_rally.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        uk_rally.difficulty = 2;
        assert_eq!(uk_rally.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);

        let mut progress = SingleRallyProgress::default();
        progress.record_stage(DriveStage::FINLAND, 142.5);
        progress.record_stage(DriveStage::new(crate::drive::RallyCountry::Finland, 2), 138.25);
        progress.record_stage(DriveStage::new(crate::drive::RallyCountry::Finland, 3), 96.5);
        progress.record_stage(DriveStage::new(crate::drive::RallyCountry::Finland, 4), 144.0);
        assert!((progress.total_time() - 521.25).abs() < 1e-4);
        progress.record_stage(DriveStage::new(crate::drive::RallyCountry::Finland, 2), 135.0);
        assert_eq!(progress.stages.len(), 4);
        assert!((progress.total_time() - 518.0).abs() < 1e-4);
        progress.clear();
        assert!(progress.stages.is_empty());
    }

    #[test]
    fn finland_stages_1_to_10_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 0,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected = [
            DriveStage::FINLAND,
            DriveStage::new(crate::drive::RallyCountry::Finland, 2),
            DriveStage::new(crate::drive::RallyCountry::Finland, 3),
            DriveStage::new(crate::drive::RallyCountry::Finland, 4),
            DriveStage::new(crate::drive::RallyCountry::Finland, 5),
            DriveStage::new(crate::drive::RallyCountry::Finland, 6),
            DriveStage::new(crate::drive::RallyCountry::Finland, 7),
            DriveStage::new(crate::drive::RallyCountry::Finland, 8),
            DriveStage::new(crate::drive::RallyCountry::Finland, 9),
            DriveStage::new(crate::drive::RallyCountry::Finland, 10),
        ];
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(10), None);

        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);

        for idx in 0..10 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7);
            assert_eq!(selection.service_after_stage(idx), want_service, "stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/finDay{expected_day}.bfl")
            );
        }

        let mut settings = Settings::default();
        let mut custom = DriveStage::FINLAND.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::Finland, 5), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn italy_stages_1_to_10_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 6,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected: Vec<DriveStage> = (1..=10)
            .map(|n| DriveStage::new(crate::drive::RallyCountry::Italy, n))
            .collect();
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(10), None);
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        for idx in 0..10 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7);
            assert_eq!(selection.service_after_stage(idx), want_service, "italy stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/itaDay{expected_day}.bfl")
            );
        }
        let mut settings = Settings::default();
        let mut custom = DriveStage::ITALY.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::Italy, 5), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn service_save_restores_the_weather_transmission_and_captured_setup() -> crate::Result<()> {
        let rally = Selection {
            weather: 5,
            transmission: 0,
            ..Selection::default()
        };
        let mut setup = CarSetup::default();
        setup.adjust(Adjustment::Suspension, 3);
        let settings = Settings {
            service_save: Some(ServiceSave {
                rally,
                setup,
                car_state: crate::drive::PersistentCarState::default(),
            }),
            ..Settings::default()
        };
        let restored: Settings = serde_json::from_slice(&serde_json::to_vec(&settings)?)?;
        let save = restored.service_save.expect("saved stage");
        assert!(save.rally.resumable());
        assert_eq!(save.rally.weather, 5);
        assert_eq!(save.rally.transmission, 0);
        assert_eq!(save.setup, setup);
        assert!(
            serde_json::from_str::<Settings>("{}")?
                .service_save
                .is_none()
        );
        Ok(())
    }

    #[test]
    fn france_stages_1_to_10_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 2,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected: Vec<DriveStage> = (1..=10)
            .map(|n| DriveStage::new(crate::drive::RallyCountry::France, n))
            .collect();
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(10), None);
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        for idx in 0..10 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7);
            assert_eq!(selection.service_after_stage(idx), want_service, "france stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/fraDay{expected_day}.bfl")
            );
        }
        let mut settings = Settings::default();
        let mut custom = DriveStage::FRANCE.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::France, 5), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn france_briefing_and_records_use_the_selected_stage() -> crate::Result<()> {
        let mut selection = Selection {
            country: 2,
            ..Selection::default()
        };
        for mode in [0x0f, 0x10] {
            selection.mode = mode;
            for stage in 0..10 {
                selection.stage = stage;
                assert!(selection.playable(), "france stage {stage} mode {mode:#x}");
            }
            selection.stage = 10;
            assert!(!selection.playable());
        }

        let mut record: Record =
            serde_json::from_str(r#"{"name":"Pilote","mode":356,"time":125.0}"#)?;
        assert!(record.matches(0x164, None, DriveStage::FINLAND));
        assert!(!record.matches(0x164, None, DriveStage::FRANCE));
        record.stage = DriveStage::FRANCE;
        assert!(!record.matches(0x164, None, DriveStage::FRANCE));
        record.course_revision = 1;
        let record: Record = serde_json::from_str(&serde_json::to_string(&record)?)?;
        assert!(record.matches(0x164, None, DriveStage::FRANCE));
        assert!(!record.matches(0x164, None, DriveStage::FINLAND));
        Ok(())
    }

    #[test]
    fn sweden_rally_uses_its_own_winter_setup() -> crate::Result<()> {
        let mut selection = Selection {
            country: 3,
            ..Selection::default()
        };
        for mode in [0x0f, 0x10] {
            selection.mode = mode;
            for stage in 0..11 {
                selection.stage = stage;
                assert!(selection.playable(), "sweden stage {stage} mode {mode:#x}");
            }
            selection.stage = 11;
            assert!(!selection.playable());
        }
        selection.stage = 0;
        assert_eq!(selection.stage_name(0), "swe01");

        let mut settings = Settings::default();
        let stage = DriveStage::SWEDEN;
        let mut winter = settings.saved_setup(None, stage).unwrap();
        assert_eq!(winter.tires, crate::drive::Tires::Snow);
        winter.tires = crate::drive::Tires::WetGravel;
        settings.set_setup(None, stage, winter);
        let restored: Settings = serde_json::from_str(&serde_json::to_string(&settings)?)?;
        assert_eq!(restored.saved_setup(None, stage), Some(winter));
        for other in [DriveStage::FINLAND, DriveStage::FRANCE] {
            assert_eq!(
                restored.saved_setup(None, other),
                Some(other.default_206_setup())
            );
        }
        Ok(())
    }

    #[test]
    fn sweden_stages_1_to_11_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 3,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected: Vec<DriveStage> = (1..=11)
            .map(|n| DriveStage::new(crate::drive::RallyCountry::Sweden, n))
            .collect();
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(11), None);
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
        for idx in 0..11 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7 | 9);
            assert_eq!(selection.service_after_stage(idx), want_service, "sweden stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/sweDay{expected_day}.bfl")
            );
        }
        let mut settings = Settings::default();
        let mut custom = DriveStage::SWEDEN.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::Sweden, 6), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn australia_stages_1_to_10_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 4,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected: Vec<DriveStage> = (1..=10)
            .map(|n| DriveStage::new(crate::drive::RallyCountry::Australia, n))
            .collect();
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(10), None);
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        for idx in 0..10 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7);
            assert_eq!(selection.service_after_stage(idx), want_service, "australia stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/ausDay{expected_day}.bfl")
            );
        }
        let mut settings = Settings::default();
        let mut custom = DriveStage::AUSTRALIA.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::Australia, 5), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn kenya_stages_1_to_11_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 5,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected: Vec<DriveStage> = (1..=11)
            .map(|n| DriveStage::new(crate::drive::RallyCountry::Kenya, n))
            .collect();
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(11), None);
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
        for idx in 0..11 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7 | 9);
            assert_eq!(selection.service_after_stage(idx), want_service, "kenya stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/kenDay{expected_day}.bfl")
            );
        }
        let mut settings = Settings::default();
        let mut custom = DriveStage::KENYA.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::Kenya, 5), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn uk_stages_1_to_11_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 7,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected: Vec<DriveStage> = (1..=11)
            .map(|n| DriveStage::new(crate::drive::RallyCountry::Uk, n))
            .collect();
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(11), None);
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
        for idx in 0..11 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7 | 9);
            assert_eq!(selection.service_after_stage(idx), want_service, "uk stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/ukDay{expected_day}.bfl")
            );
        }
        let mut settings = Settings::default();
        let mut custom = DriveStage::UK.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::new(crate::drive::RallyCountry::Uk, 5), custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn france_206_stock_setup_and_saved_edits_are_independent_of_finland() {
        let mut settings: Settings = serde_json::from_str(
            r#"{"car_setup":{"tires":"wet_gravel","gearing":-5,"suspension":8}}"#,
        )
        .unwrap();
        let finland = settings.saved_setup(None, DriveStage::FINLAND).unwrap();
        let stock = DriveStage::FRANCE.default_206_setup();
        let mut france = settings.saved_setup(None, DriveStage::FRANCE).unwrap();
        assert_eq!(france, stock);
        assert_eq!(france.tires, crate::drive::Tires::DryTarmac);
        assert_eq!(france.final_drive_percent(), 167.5);
        assert_eq!(france.spring_rate_percent(), 125.0);
        assert_eq!(france.ride_height_mm(), -44);
        assert_eq!(france.front_power_percent(), 50);
        assert_eq!(france.front_brake_percent(), 64);
        assert_eq!(france.brake_power_percent(), 160);
        assert_eq!(france.steering_rate_percent(), 46);
        for adjustment in Adjustment::ALL.into_iter().skip(1) {
            assert_eq!(
                france.position_from(adjustment, stock),
                adjustment.last_position() / 2
            );
        }
        for (level, ratio) in [182.5, 175.0, 167.5, 160.0, 152.5].into_iter().enumerate() {
            france.set_position_from(Adjustment::Gearing, level as i32, stock);
            assert_eq!(france.final_drive_percent(), ratio);
        }
        france.set_position_from(Adjustment::Gearing, 0, stock);
        france.set_position_from(Adjustment::Suspension, 10, stock);
        france.tires = crate::drive::Tires::WetTarmac;
        settings.set_setup(None, DriveStage::FRANCE, france);
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(restored.saved_setup(None, DriveStage::FRANCE), Some(france));
        assert_eq!(france.ride_height_mm(), -49);
        assert_eq!(
            restored.saved_setup(None, DriveStage::FINLAND),
            Some(finland)
        );
        assert_eq!(
            restored.saved_setup(Some("stratos"), DriveStage::FRANCE),
            None
        );
    }

    #[test]
    fn rally_setups_keep_each_stage_and_round_trip_the_new_detent_ends() -> crate::Result<()> {
        let mut settings = Settings::from_json_bytes(
            br#"{"sdk_setups":{"stratos":{"tires":"dry_tarmac","gearing":-12.5,"suspension":10,"brake_power":20,"steering":-1}}}"#,
        )?;
        let stratos = Some("stratos");
        let france = DriveStage::FRANCE;
        let sweden = DriveStage::SWEDEN;
        let stock = france.default_car_setup(stratos, Default::default());
        assert_eq!(settings.saved_setup(stratos, france), Some(stock));
        assert_eq!(settings.saved_setup(stratos, sweden), None);
        assert_eq!(stock.ride_height_mm(), -24);
        assert_eq!(stock.position_from(Adjustment::Steering, stock), 5);

        let mut stratos_france = stock;
        stratos_france.set_position_from(Adjustment::Steering, 0, stock);
        settings.set_setup(stratos, france, stratos_france);
        let stock = sweden.default_206_setup();
        assert_eq!(stock.ride_height_mm(), 25);
        let mut sweden_206 = stock;
        sweden_206.set_position_from(Adjustment::Suspension, 0, stock);
        settings.set_setup(Some(crate::drive::DEFAULT_CAR), sweden, sweden_206);

        let restored: Settings = serde_json::from_slice(&serde_json::to_vec(&settings)?)?;
        assert_eq!(restored.saved_setup(stratos, france), Some(stratos_france));
        assert_eq!(restored.saved_setup(stratos, sweden), None);
        assert_eq!(restored.saved_setup(None, sweden), Some(sweden_206));
        assert_eq!(restored.saved_setup(None, france), Some(france.default_206_setup()));
        Ok(())
    }

    #[test]
    fn legacy_settings_use_the_default_setup_and_edits_survive_serialization() {
        let mut settings: Settings =
            serde_json::from_str(r#"{"language":1,"resolution":4}"#).unwrap();
        assert_eq!(
            settings.saved_setup(Some("stratos"), DriveStage::FINLAND),
            None
        );
        assert_eq!(settings.car_setup, CarSetup::default());
        assert_eq!(settings.car_setup.tires, crate::drive::Tires::DryGravel);
        assert_eq!(settings.car_setup.final_drive_percent(), 137.5);
        assert_eq!(settings.car_setup.spring_rate_percent(), 130.0);
        assert_eq!(settings.car_setup.ride_height_mm(), 0);
        assert_eq!(settings.car_setup.front_power_percent(), 50);
        assert_eq!(settings.car_setup.front_brake_percent(), 64);
        assert_eq!(settings.car_setup.brake_power_percent(), 160);
        assert_eq!(settings.car_setup.steering_rate_percent(), 91);
        for adjustment in Adjustment::ALL.into_iter().skip(1) {
            assert_eq!(
                settings.car_setup.position(adjustment),
                adjustment.last_position() / 2
            );
        }
        for (gearing, expected) in [
            (-15.0, 160.0),
            (-12.5, 152.5),
            (-10.0, 145.0),
            (-7.5, 145.0),
            (-5.0, 130.0),
            (0.0, 130.0),
            (10.0, 130.0),
        ] {
            let legacy_bytes =
                serde_json::to_vec(&serde_json::json!({ "car_setup": { "gearing": gearing } }))
                    .unwrap();
            let legacy = Settings::from_json_bytes(&legacy_bytes).unwrap();
            assert_eq!(
                legacy
                    .saved_setup(None, DriveStage::FINLAND)
                    .unwrap()
                    .final_drive_percent(),
                expected
            );
        }
        for (saved, rate, height) in [
            (-15, 115.0, 25),
            (-10, 115.0, 25),
            (-6, 124.0, 10),
            (-5, 130.0, 0),
        ] {
            let setup: CarSetup =
                serde_json::from_value(serde_json::json!({ "suspension": saved })).unwrap();
            assert_eq!(setup.spring_rate_percent(), rate);
            assert_eq!(setup.ride_height_mm(), height);
        }
        settings.car_setup.adjust(Adjustment::Tires, 1);
        settings.car_setup.adjust(Adjustment::BrakeBias, -2);
        settings.car_setup.adjust(Adjustment::Gearing, -1);
        settings.car_setup.adjust(Adjustment::Suspension, 5);
        let mut stratos = CarSetup::default();
        stratos.adjust(Adjustment::Suspension, -1);
        settings.set_setup(Some("stratos"), DriveStage::FINLAND, stratos);
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(
            restored.saved_setup(Some("stratos"), DriveStage::FINLAND),
            Some(stratos)
        );
        assert_eq!(restored.saved_setup(Some("stratos"), DriveStage::FRANCE), None);
        assert_eq!(
            restored.saved_setup(Some("mini"), DriveStage::FINLAND),
            None
        );
        assert_eq!(restored.car_setup, settings.car_setup);
        assert_eq!(restored.car_setup.final_drive_percent(), 145.0);
        assert_eq!(restored.car_setup.ride_height_mm(), -25);
        assert_eq!(restored.resolution, 4);
    }

    #[test]
    fn aspect_ratio_switches_to_closest_resolution_and_preserves_legacy_json() {
        let legacy: Settings = serde_json::from_str(r#"{"language":1,"resolution":4}"#).unwrap();
        assert_eq!(legacy.aspect_ratio, 0);
        assert_eq!(legacy.resolution_size(), (1600, 1200));

        let mut settings = legacy;
        settings.set_aspect_ratio(2);
        assert_eq!(ASPECT_RATIOS[settings.aspect_ratio].label, "16:9");
        assert_eq!(settings.resolution_size(), (1920, 1080));

        settings.set_aspect_ratio(3);
        assert_eq!(ASPECT_RATIOS[settings.aspect_ratio].label, "21:9");
        assert_eq!(settings.resolution_size(), (2560, 1080));

        settings.set_aspect_ratio(4);
        assert_eq!(ASPECT_RATIOS[settings.aspect_ratio].label, "32:9");
        assert_eq!(settings.resolution_size(), (3840, 1080));

        let fresh = Settings::default();
        assert_eq!(ASPECT_RATIOS[fresh.aspect_ratio].label, "16:9");
        assert_eq!(fresh.resolution_size(), (1280, 720));
    }

    #[test]
    fn view_distances_expose_effective_ranges_and_infinite_mode() {
        assert_eq!(VIEW_DISTANCES[0].label(), "145 m");
        assert_eq!(VIEW_DISTANCES[2].label(), "280 m");
        assert_eq!(VIEW_DISTANCES[5], ViewDistance::Infinite);
        assert_eq!(VIEW_DISTANCES[5].label(), "∞");
        assert_eq!(VIEW_DISTANCES[5].fog_range(), [0.0, 0.0]);
        assert_eq!(VIEW_DISTANCES[5].scenery_distance(), None);
        assert!(VIEW_DISTANCES[5].camera_z_far() >= 5000.0);

        for distance in &VIEW_DISTANCES[..5] {
            let [start, end] = distance.fog_range();
            assert!(start > 0.0 && end > start);
            assert!(distance.camera_z_far() >= end);
            assert!(distance.scenery_distance().unwrap() >= end);
        }
    }

    #[test]
    fn first_stage_of_all_eight_rallies_is_playable_with_independent_setups() {
        let new_rallies = [
            (1, DriveStage::GREECE, "SetupRep/1024/greDay1.bfl", false),
            (4, DriveStage::AUSTRALIA, "SetupRep/1024/ausDay1.bfl", false),
            (5, DriveStage::KENYA, "SetupRep/1024/kenDay1.bfl", false),
            (6, DriveStage::ITALY, "SetupRep/1024/itaDay1.bfl", true),
            (7, DriveStage::UK, "SetupRep/1024/ukDay1.bfl", false),
        ];
        for country in 0..COUNTRIES.len() {
            let selection = Selection {
                country,
                stage: 0,
                ..Selection::default()
            };
            assert!(
                selection.drive_stage(0).is_some(),
                "ES1 du pays {country} doit être raccordée"
            );
        }
        let mut settings = Settings::default();
        let finland_before = settings.saved_setup(None, DriveStage::FINLAND).unwrap();
        let france_before = settings.saved_setup(None, DriveStage::FRANCE).unwrap();
        let sweden_before = settings.saved_setup(None, DriveStage::SWEDEN).unwrap();

        for (country, stage, expected_pack, tarmac) in new_rallies {
            let mut selection = Selection {
                country,
                stage: 0,
                mode: 0x0f,
                ..Selection::default()
            };
            assert_eq!(selection.drive_stage(0), Some(stage));
            assert_eq!(
                selection.drive_stage(1),
                Some(DriveStage::new(crate::drive::RallyCountry::from_index(country).unwrap(), 2))
            );
            assert!(selection.playable());
            assert_eq!(selection.service_pack(), expected_pack);
            selection.mode = 0x10;
            assert!(selection.playable());
            selection.mode = 0x0d;
            assert!(selection.playable());
            selection.mode = 0x0f;
            selection.stage = 1;
            assert!(selection.playable());

        let stock_206 = stage.default_206_setup();
        let stock_205 = stage.default_car_setup(Some("205"), Default::default());
        let stock_stratos = stage.default_car_setup(Some("stratos"), Default::default());
        if tarmac {
            assert!(stock_206.is_tarmac_suspension());
            assert_eq!(stock_206.tires, crate::drive::Tires::DryTarmac);
            assert!(stock_205.is_tarmac_suspension());
            assert_eq!(stock_205.tires, crate::drive::Tires::DryTarmac);
            assert_eq!(stock_205.ride_height_mm(), -24);
            assert_eq!(
                stock_stratos,
                DriveStage::FRANCE.default_car_setup(Some("stratos"), Default::default())
            );
        } else {
            assert!(!stock_206.is_tarmac_suspension());
            assert!(!stock_205.is_tarmac_suspension());
            let expected_tires = match stage.rally {
                crate::drive::RallyCountry::Sweden => crate::drive::Tires::Snow,
                crate::drive::RallyCountry::Uk => crate::drive::Tires::DryMud,
                _ => crate::drive::Tires::DryGravel,
            };
            assert_eq!(stock_205.tires, expected_tires);
        }

            let mut edited = stock_206;
            edited.set_position_from(Adjustment::Steering, 1, stock_206);
            settings.set_setup(None, stage, edited);
        }

        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(
            restored.saved_setup(None, DriveStage::FINLAND),
            Some(finland_before)
        );
        assert_eq!(
            restored.saved_setup(None, DriveStage::FRANCE),
            Some(france_before)
        );
        assert_eq!(
            restored.saved_setup(None, DriveStage::SWEDEN),
            Some(sweden_before)
        );
        for (_, stage, _, _) in new_rallies {
            let stock = stage.default_206_setup();
            let mut expected = stock;
            expected.set_position_from(Adjustment::Steering, 1, stock);
            assert_eq!(restored.saved_setup(None, stage), Some(expected));
        }
    }

    #[test]
    fn hdr_settings_preserve_legacy_json_clamp_and_menu_rows() {
        let legacy: Settings = serde_json::from_str(r#"{"language":1,"resolution":2}"#).unwrap();
        assert_eq!(legacy.hdr_mode, 0);
        assert_eq!(legacy.hdr_peak, 0);
        assert_eq!(legacy.hdr_paper_white, 0);
        assert_eq!(legacy.hdr_ui_nits, 0);
        assert!(legacy.rt_reflections);
        assert!(legacy.taa);
        let cfg = legacy.hdr_config();
        assert_eq!(cfg.mode, crate::gfx::HdrMode::Auto);
        assert_eq!(cfg.peak_nits, None);
        assert_eq!(cfg.scene_paper_white_nits, None);
        assert_eq!(cfg.ui_paper_white_nits, None);

        // Out-of-range indices clamp safely in hdr_config() and row rendering.
        let oob = Settings {
            hdr_mode: 99,
            hdr_peak: 99,
            hdr_paper_white: 99,
            hdr_ui_nits: 99,
            ..Settings::default()
        };
        let oob_cfg = oob.hdr_config();
        assert_eq!(oob_cfg.mode, crate::gfx::HdrMode::Off);
        assert_eq!(oob_cfg.peak_nits, Some(1000.0));
        assert_eq!(oob_cfg.scene_paper_white_nits, Some(300.0));
        assert_eq!(oob_cfg.ui_paper_white_nits, Some(300.0));

        let mut menu_labels = vec![String::new(); 0x200];
        menu_labels[0x67] = "Retour".to_owned();
        menu_labels[0x133] = "Non".to_owned();
        menu_labels[0x134] = "Oui".to_owned();
        menu_labels[0x1b4] = "Détail".to_owned();
        menu_labels[0x1d1] = "Résolution".to_owned();
        menu_labels[0x1d3] = "Vue".to_owned();
        let text = Strings {
            menu: menu_labels,
            race: Vec::new(),
            service: Vec::new(),
            credits: String::new(),
        };
        let rally = Selection::default();
        let adv = rows(Page::GraphicsAdvanced, &text, &legacy, &rally);
        assert_eq!(adv.len(), 13);
        assert!(matches!(adv[0].action, Some(Action::Change(Setting::AspectRatio, _))));
        assert!(matches!(adv[1].action, Some(Action::Change(Setting::Resolution, _))));
        assert!(matches!(adv[2].action, Some(Action::Change(Setting::View, _))));
        assert_eq!(adv[3].label, "Heure du jour");
        assert!(matches!(
            adv[3].action,
            Some(Action::Change(Setting::TimeOfDay, 8))
        ));
        assert_eq!(adv[4].label, "HDR");
        assert!(matches!(adv[4].action, Some(Action::Open(Page::Hdr))));
        assert_eq!(adv[5].label, "Reflets Ray Tracing");
        assert!(matches!(adv[5].action, Some(Action::Change(Setting::RtReflections, 2))));
        assert_eq!(adv[6].label, "Anti-aliasing (TAA)");
        assert!(matches!(adv[6].action, Some(Action::Change(Setting::Taa, 2))));
        assert_eq!(adv[7].label, "Effets de lentille");
        assert!(matches!(adv[7].action, Some(Action::Change(Setting::LensEffects, 2))));
        assert!(legacy.lens_effects);
        assert_eq!(adv[8].label, "FOV Cockpit");
        assert!(matches!(
            adv[8].action,
            Some(Action::Change(Setting::CockpitFov, 7))
        ));
        assert_eq!(adv[9].label, "Mouvement tête");
        assert!(matches!(
            adv[9].action,
            Some(Action::Change(Setting::CockpitHeadMotion, 3))
        ));
        assert_eq!(adv[10].label, "Particules");
        assert!(matches!(
            adv[10].action,
            Some(Action::Change(Setting::ParticleQuality, 3))
        ));
        assert_eq!(legacy.cockpit_fov_degrees(), 64);
        assert!((legacy.cockpit_fov_rad() - 64.0_f32.to_radians()).abs() < 1e-5);
        assert_eq!(legacy.cockpit_head_motion_percent(), 100);
        assert!((legacy.cockpit_head_motion_scale() - 1.0).abs() < 1e-5);
        assert_eq!(Page::Hdr.title_text(&text.menu), "HDR");
        assert_eq!(legacy.time_of_day, 0);
        assert_eq!(Settings::default().view_distance(), ViewDistance::Infinite);
        assert!(Settings::default().ghost_car);
        assert!(legacy.ghost_car);
        let gfx = rows(Page::Graphics, &text, &legacy, &rally);
        assert!(gfx.iter().any(|row| {
            row.label == "Voiture fantôme"
                && matches!(row.action, Some(Action::Change(Setting::GhostCar, 2)))
        }));
        let mut tt = Selection::default();
        tt.mode = 0x10;
        assert!(tt.is_time_trial());
        for mode in [0x0c, 0x0d, 0x0f] {
            tt.mode = mode;
            assert!(!tt.is_time_trial());
        }

        for lang in 0..5 {
            let mut s = Settings::default();
            s.language = lang;
            s.hdr_peak = 2; // 400 nits
            s.hdr_paper_white = 5; // 200 nits
            s.hdr_ui_nits = 4; // 150 nits
            let hdr_rows = rows(Page::Hdr, &text, &s, &rally);
            assert_eq!(hdr_rows.len(), 5);
            assert_eq!(hdr_rows[1].value.as_deref(), Some("400 nits"));
            assert_eq!(hdr_rows[2].value.as_deref(), Some("200 nits"));
            assert_eq!(hdr_rows[3].value.as_deref(), Some("150 nits"));
            for row in &hdr_rows {
                assert!(!row.label.contains('²'));
                if let Some(v) = &row.value {
                    assert!(!v.contains('²'));
                }
            }
        }
    }

    #[test]
    fn binaural_label_covers_all_five_languages() {
        assert_eq!(binaural_label(0), "Headphones 3D (HRTF)");
        assert_eq!(binaural_label(1), "Casque 3D (HRTF)");
        assert_eq!(binaural_label(2), "Auriculares 3D (HRTF)");
        assert_eq!(binaural_label(3), "Cuffie 3D (HRTF)");
        assert_eq!(binaural_label(4), "3D-Kopfhörer (HRTF)");
    }

    #[test]
    fn legacy_setups_migrate_transparently_into_unified_btreemap() {
        let stock_fr = DriveStage::FRANCE.default_206_setup();
        let mut custom_fr = stock_fr;
        custom_fr.set_position_from(Adjustment::BrakePower, 4, stock_fr);
        let stock_stratos = DriveStage::GREECE.default_car_setup(Some("stratos"), Default::default());
        let mut custom_stratos = stock_stratos;
        custom_stratos.set_position_from(Adjustment::Gearing, 1, stock_stratos);
        let json = serde_json::json!({
            "france_206_setup": custom_fr,
            "stratos_setups": { "greece": custom_stratos },
            "sdk_setups": { "mini": custom_stratos }
        });
        let loaded = Settings::from_json_bytes(&serde_json::to_vec(&json).unwrap()).unwrap();
        assert_eq!(
            loaded
                .saved_setup(None, DriveStage::FRANCE)
                .unwrap()
                .position_from(Adjustment::BrakePower, stock_fr),
            4
        );
        assert_eq!(
            loaded
                .saved_setup(Some("stratos"), DriveStage::GREECE)
                .unwrap()
                .position_from(Adjustment::Gearing, stock_stratos),
            1
        );
        let stock_mini = DriveStage::FINLAND.default_car_setup(Some("mini"), Default::default());
        assert_eq!(
            loaded
                .saved_setup(Some("mini"), DriveStage::FINLAND)
                .unwrap()
                .position_from(Adjustment::Gearing, stock_mini),
            custom_stratos.position_from(Adjustment::Gearing, stock_mini)
        );
        // Round-trip via unified `setups` map.
        let bytes = serde_json::to_vec(&loaded).unwrap();
        let round_trip = Settings::from_json_bytes(&bytes).unwrap();
        assert_eq!(
            round_trip
                .saved_setup(None, DriveStage::FRANCE)
                .unwrap()
                .position_from(Adjustment::BrakePower, stock_fr),
            4
        );
        assert_eq!(
            round_trip
                .saved_setup(Some("stratos"), DriveStage::GREECE)
                .unwrap()
                .position_from(Adjustment::Gearing, stock_stratos),
            1
        );
    }

    #[test]
    fn championship_progresses_across_eight_countries_and_awards_wrc_points() {
        let mut champ = ChampionshipSave::new(
            Selection::default(),
            CarSetup::default(),
            "Driver",
            "Peugeot 206 WRC",
        );
        assert_eq!(champ.rally.mode, 0x0c);
        assert_eq!(champ.rally.country, CHAMPIONSHIP_COUNTRIES[0]);
        assert!(champ.rally.playable());
        champ.award_rally_points(&[
            ("Driver".into(), "Peugeot 206 WRC".into(), true),
            ("Colin McRae".into(), "Ford Focus WRC".into(), false),
            ("Richard Burns".into(), "Subaru Impreza WRC".into(), false),
        ]);
        assert_eq!(champ.standings[0].driver, "Driver");
        assert_eq!(champ.standings[0].points, 10);
        assert_eq!(champ.standings[1].points, 6);
        assert_eq!(champ.standings[2].points, 4);
        for expected_round in 1..CHAMPIONSHIP_COUNTRIES.len() {
            assert!(champ.advance_round());
            assert_eq!(champ.round, expected_round);
            assert_eq!(champ.rally.country, CHAMPIONSHIP_COUNTRIES[expected_round]);
            assert!(champ.rally.playable());
        }
        assert!(!champ.advance_round());
        assert!(champ.finished);
    }

    #[test]
    fn all_cars_and_rallies_center_every_slider_and_round_trip_extremes() {
        let cars = [None, Some("stratos"), Some("impreza"), Some("mini"), Some("205")];
        let rallies = [
            DriveStage::FINLAND,
            DriveStage::GREECE,
            DriveStage::FRANCE,
            DriveStage::SWEDEN,
            DriveStage::AUSTRALIA,
            DriveStage::KENYA,
            DriveStage::ITALY,
            DriveStage::UK,
        ];
        for car in cars {
            for stage in rallies {
                let stock = stage.default_car_setup(car, Default::default());
                for item in Adjustment::ALL.into_iter().skip(1) {
                    assert_eq!(
                        stock.position_from(item, stock),
                        item.last_position() / 2,
                        "car={car:?} stage={stage:?} item={item:?}"
                    );
                }
                for pos in [0, 1] {
                    let mut extreme = stock;
                    for item in Adjustment::ALL.into_iter().skip(1) {
                        let target = if pos == 0 { 0 } else { item.last_position() };
                        extreme.set_position_from(item, target, stock);
                    }
                    let json = serde_json::to_string(&extreme).unwrap();
                    let decoded: CarSetup = serde_json::from_str(&json).unwrap();
                    let restored = decoded.fit_range(stock);
                    assert_eq!(
                        restored, extreme,
                        "car={car:?} stage={stage:?} extreme={pos}"
                    );
                }
            }
        }
    }

    #[test]
    fn championship_save_roundtrips_car_state_and_defaults_legacy_json() {
        let mut champ = ChampionshipSave::new(
            Selection::default(),
            CarSetup::default(),
            "Driver",
            "Peugeot 206 WRC",
        );
        champ.car_state.broken_windows = [true, false, true, false];
        champ.car_state.shell_offsets = vec![glam::vec3(0.1, -0.2, 0.3)];
        champ.car_state.damage.levels[crate::drive::damage::PartId::Body.index()] = 0.45;
        let json = serde_json::to_string(&champ).unwrap();
        let restored: ChampionshipSave = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.car_state.broken_windows, [true, false, true, false]);
        assert_eq!(restored.car_state.shell_offsets.len(), 1);
        assert!((restored.car_state.shell_offsets[0].x - 0.1).abs() < 1e-6);
        assert!(
            (restored.car_state.damage.levels[crate::drive::damage::PartId::Body.index()] - 0.45)
                .abs()
                < 1e-6
        );

        let mut legacy_val: serde_json::Value = serde_json::from_str(&json).unwrap();
        legacy_val.as_object_mut().unwrap().remove("car_state");
        let legacy: ChampionshipSave = serde_json::from_value(legacy_val).unwrap();
        assert_eq!(legacy.car_state.broken_windows, [false; 4]);
        assert!(legacy.car_state.shell_offsets.is_empty());
    }

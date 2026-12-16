// The packed .cod words use a four-bit turn class and a two-bit direction.
pub struct Call {
    pub sprite: Option<usize>,
    pub left: bool,
    pub caution: bool,
    pub words: Vec<&'static str>,
}

impl Call {
    pub fn from_word(word: u32) -> Self {
        let turn = (word & 15) as usize;
        let direction = (word >> 4) & 3;
        let obstacle = ((word >> 17) & 15) as usize;
        let severity = (word >> 21) & 3;
        let distance = ((word >> 6) & 15) as usize;
        let turn_modifier = ((word >> 12) & 7) as usize;
        let height_modifier = ((word >> 15) & 3) as usize;
        let surface = ((word >> 25) & 7) as usize;
        let caution = severity != 0 || direction == 0 && matches!(obstacle, 1 | 2 | 14);
        let sprite = if caution {
            Some(7)
        } else if direction != 0 && (1..=8).contains(&turn) {
            Some([0, 6, 5, 4, 3, 2, 2, 1, 0][turn])
        } else {
            None
        };

        let mut words = Vec::new();
        let mut say = |word| {
            if let Some(word) = word {
                words.push(word);
            }
        };
        say([
            None,
            Some("and"),
            Some("into"),
            Some("30"),
            Some("50"),
            Some("70"),
            Some("100"),
            Some("120"),
            Some("150"),
            Some("200"),
            Some("200"),
            Some("200"),
            Some("200"),
            None,
            None,
            None,
        ][distance]);
        if direction != 0 {
            say([
                None,
                Some("six"),
                Some("five"),
                Some("four"),
                Some("three"),
                Some("two"),
                Some("one"),
                Some("openhairpin"),
                Some("hairpin"),
                Some("straight"),
                None,
                None,
                None,
                None,
                None,
                None,
            ][turn]);
            say([None, Some("left"), Some("right"), None][direction as usize]);
        } else if turn == 9 {
            say(Some("straight"));
        }
        say([
            None,
            Some("tightens"),
            Some("opens"),
            Some("verylong"),
            None,
            None,
            None,
            None,
        ][turn_modifier]);
        say([None, Some("over"), Some("turn"), None][height_modifier]);
        say([
            None,
            Some("caution"),
            Some("care"),
            Some("bridge"),
            Some("gate"),
            Some("logs"),
            Some("rocks"),
            Some("through"),
            Some("narrows"),
            Some("jump"),
            Some("crest"),
            Some("post"),
            Some("ditch"),
            Some("mud"),
            Some("jump_maybe"),
            Some("ruts"),
        ][obstacle]);
        say([
            None,
            Some("onto_tarmac"),
            Some("onto_snow"),
            Some("onto_gravel"),
            Some("onto_mud"),
            Some("onto_ice"),
            Some("stop_ditch"),
            Some("ok"),
        ][surface]);
        Self {
            sprite,
            left: direction == 1 && !caution,
            caution,
            words,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pack(
        turn: u32,
        direction: u32,
        distance: u32,
        turn_modifier: u32,
        height_modifier: u32,
        obstacle: u32,
        severity: u32,
        surface: u32,
    ) -> u32 {
        (turn & 15)
            | ((direction & 3) << 4)
            | ((distance & 15) << 6)
            | ((turn_modifier & 7) << 12)
            | ((height_modifier & 3) << 15)
            | ((obstacle & 15) << 17)
            | ((severity & 3) << 21)
            | ((surface & 7) << 25)
    }

    #[test]
    fn decodes_numbered_left_and_right_turns_with_sprites_and_direction() {
        let left_four = Call::from_word(pack(3, 1, 0, 0, 0, 0, 0, 0));
        assert_eq!(left_four.sprite, Some(4));
        assert!(left_four.left);
        assert!(!left_four.caution);
        assert_eq!(left_four.words, vec!["four", "left"]);

        let right_hairpin = Call::from_word(pack(8, 2, 0, 0, 0, 0, 0, 0));
        assert_eq!(right_hairpin.sprite, Some(0));
        assert!(!right_hairpin.left);
        assert!(!right_hairpin.caution);
        assert_eq!(right_hairpin.words, vec!["hairpin", "right"]);
    }

    #[test]
    fn decodes_caution_from_severity_or_obstacle_without_direction() {
        let severe = Call::from_word(pack(2, 1, 0, 0, 0, 0, 1, 0));
        assert!(severe.caution);
        assert_eq!(severe.sprite, Some(7));
        assert!(!severe.left);

        for (obstacle, expected) in [(1, "caution"), (2, "care"), (14, "jump_maybe")] {
            let call = Call::from_word(pack(0, 0, 0, 0, 0, obstacle, 0, 0));
            assert!(call.caution);
            assert_eq!(call.sprite, Some(7));
            assert_eq!(call.words, vec![expected]);
        }
    }

    #[test]
    fn decodes_distances_and_connectors() {
        assert_eq!(Call::from_word(pack(0, 0, 1, 0, 0, 0, 0, 0)).words, vec!["and"]);
        assert_eq!(Call::from_word(pack(0, 0, 2, 0, 0, 0, 0, 0)).words, vec!["into"]);
        assert_eq!(Call::from_word(pack(0, 0, 3, 0, 0, 0, 0, 0)).words, vec!["30"]);
        assert_eq!(Call::from_word(pack(0, 0, 9, 0, 0, 0, 0, 0)).words, vec!["200"]);
        assert_eq!(Call::from_word(pack(0, 0, 12, 0, 0, 0, 0, 0)).words, vec!["200"]);
        assert!(Call::from_word(pack(0, 0, 13, 0, 0, 0, 0, 0)).words.is_empty());
    }

    #[test]
    fn decodes_turn_height_obstacle_and_surface_modifiers() {
        let call = Call::from_word(pack(4, 2, 6, 1, 1, 10, 0, 3));
        assert_eq!(
            call.words,
            vec!["100", "three", "right", "tightens", "over", "crest", "onto_gravel"]
        );
        assert_eq!(call.sprite, Some(3));
        assert!(!call.left);
        assert!(!call.caution);
    }

    #[test]
    fn decodes_straight_without_direction_and_empty_word() {
        let empty = Call::from_word(0);
        assert_eq!(empty.sprite, None);
        assert!(!empty.left);
        assert!(!empty.caution);
        assert!(empty.words.is_empty());

        let straight = Call::from_word(pack(9, 0, 0, 0, 0, 0, 0, 0));
        assert_eq!(straight.sprite, None);
        assert_eq!(straight.words, vec!["straight"]);
    }
}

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

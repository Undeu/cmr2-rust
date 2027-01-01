import os
import sys
import unittest
from pathlib import Path
from unittest import mock

TOOLS_DIR = Path(__file__).resolve().parent.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import sync_notebook_doc as sync_doc


class SyncNotebookDocTests(unittest.TestCase):
    def test_bucket_routing_covers_all_seven_docs(self):
        cases = {
            "README.md": "CMR2_01_Docs_Core_Tools",
            "src/gfx/gpu/mod.rs": "CMR2_02_Gfx_Shaders",
            "src/frontend.rs": "CMR2_03_Frontend_UI",
            "src/frontend/menu.rs": "CMR2_03_Frontend_UI",
            "src/drive/live_tuning/ui.rs": "CMR2_03_Frontend_UI",
            "src/drive/physics/chassis.rs": "CMR2_04_Drive_Physique_Terrain",
            "src/drive/tire.rs": "CMR2_04_Drive_Physique_Terrain",
            "src/drive/tire_model.rs": "CMR2_04_Drive_Physique_Terrain",
            "src/drive/damage/mod.rs": "CMR2_05_Drive_Degats_Obstacles_SDK",
            "src/drive/stage.rs": "CMR2_05_Drive_Degats_Obstacles_SDK",
            "src/drive/scene/mod.rs": "CMR2_06_Drive_Scene_Ciel_Effets",
            "src/drive/atmosphere.rs": "CMR2_06_Drive_Scene_Ciel_Effets",
            "src/drive/session.rs": "CMR2_07_Drive_Audio_Session_Tests",
        }
        for path, expected in cases.items():
            with self.subTest(path=path):
                self.assertEqual(sync_doc.bucket_for(path), expected)
        self.assertEqual(set(cases.values()), set(sync_doc.DOC_NAMES))

    def test_git_info_prefers_github_ref_name(self):
        with mock.patch.dict(os.environ, {"GITHUB_REF_NAME": "wip/live"}):
            branch, commit, files = sync_doc.git_info()
        self.assertEqual(branch, "wip/live")
        self.assertTrue(commit)
        self.assertIsInstance(files, list)

    def test_build_bundles_repo_invariants(self):
        bundles = sync_doc.build_bundles()
        self.assertEqual(list(bundles.keys()), sync_doc.DOC_NAMES)

        for name, text in bundles.items():
            with self.subTest(doc=name):
                self.assertLessEqual(len(text), sync_doc.MAX_GDOC_CHARS)
                self.assertNotIn("\nFILE: Cargo.lock\n", text)
                self.assertNotIn("\nFILE: Pack-Project.bat\n", text)
                self.assertNotIn("\nFILE: Prompt/", text)
                for line in text.splitlines():
                    if line.startswith("FILE: "):
                        rel = line[len("FILE: ") :]
                        self.assertNotIn(
                            Path(rel).suffix.lower(),
                            sync_doc.BINARY_EXTS,
                            msg=f"Binary file leaked into {name}: {rel}",
                        )


if __name__ == "__main__":
    unittest.main()

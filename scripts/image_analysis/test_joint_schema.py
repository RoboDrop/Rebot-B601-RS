import unittest
from joint_schema import migrate_photo, migrate_records, SCHEMA

class SchemaTests(unittest.TestCase):
    def test_migration_is_idempotent_and_preserves_source(self):
        source=dict(features={j:dict(label=j,kind='circle',center_px=[i,i],radius_px=10,status='accepted')
                              for i,j in enumerate(['J2','J3','J4','J5'])}, measurements=[])
        source['features']['line']=dict(kind='line',joint_center_ids=['J3','J4'],label='J3–J4')
        p=migrate_photo(source)
        self.assertEqual(p['features']['J4']['label'],'R34')
        self.assertEqual(p['features']['J5']['label'],'J4')
        self.assertEqual(source['features']['J4']['label'],'J4')
        self.assertNotIn('line',p['features'])
        self.assertIn('line',p['legacy_features'])
        self.assertEqual(p,migrate_photo(p))
        self.assertEqual(p['label_schema'],SCHEMA)

    def test_evidence_pattern_identity_follows_physical_feature(self):
        old=[dict(joint='J4',bolt_count=4),dict(joint='J5',bolt_count=6,occluded=True)]
        new=migrate_records(old)
        self.assertEqual([(r['joint'],r['bolt_count']) for r in new],[('R34',4),('J4',6)])
        self.assertTrue(new[1]['occluded'])
        self.assertEqual(new,migrate_records(new))

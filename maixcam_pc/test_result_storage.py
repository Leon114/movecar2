from pathlib import Path
import os
from contextlib import contextmanager
import shutil
import uuid
import unittest
from result_storage import SessionLease, prune_sessions


class ResultStorageTests(unittest.TestCase):
    @contextmanager
    def temporary_directory(self):
        root=Path(__file__).resolve().parent
        directory=root/('.storage-test-'+uuid.uuid4().hex)
        directory.mkdir()
        try:
            yield str(directory)
        finally:
            self.assertEqual(directory.resolve().parent,root)
            self.assertFalse(directory.is_symlink() or directory.is_junction())
            shutil.rmtree(directory)

    def session(self, root, index):
        p = Path(root) / ('20261024_1200%02d_%06x' % (index,index))
        p.mkdir()
        (p/'results.json').write_text('{}')
        return p

    def test_keep_recent_three_and_never_delete_active_session(self):
        with self.temporary_directory() as d:
            sessions = [self.session(d,i) for i in range(6)]
            old_time=sessions[0].stat().st_mtime_ns
            lease = SessionLease(sessions[0])
            try:
                removed = prune_sessions(d)
                self.assertEqual(set(removed),{sessions[1].name,sessions[2].name})
                self.assertTrue(sessions[0].exists())
                self.assertEqual(len(list(Path(d).iterdir())),4)
            finally:
                lease.close()
            os.utime(sessions[0],ns=(old_time,old_time))
            prune_sessions(d)
            self.assertFalse(sessions[0].exists())
            self.assertEqual(len(list(Path(d).glob('*/results.json'))),3)
            self.assertFalse(list(Path(d).glob('*/.active.lock')))

    def test_unfamiliar_content_and_non_session_folder_survive(self):
        with self.temporary_directory() as d:
            sessions=[self.session(d,i) for i in range(5)]
            (sessions[0]/'my_notes.txt').write_text('keep')
            other=Path(d)/'project_notes'
            other.mkdir()
            (other/'results.json').write_text('{}')
            prune_sessions(d,keep=1)
            self.assertTrue((sessions[0]/'my_notes.txt').exists())
            self.assertTrue((other/'results.json').exists())

    def test_stale_worker_lock_can_be_cleaned_after_worker_exit(self):
        with self.temporary_directory() as d:
            old=self.session(d,0)
            lease=SessionLease(old)
            lease.close(remove=False)
            self.session(d,1)
            self.assertEqual(prune_sessions(d,keep=1),[old.name])

    def test_recent_order_uses_file_time_instead_of_random_name_suffix(self):
        with self.temporary_directory() as d:
            first=self.session(d,0)
            latest=self.session(d,1)
            last_by_name=self.session(d,2)
            for folder,stamp in ((first,1000),(latest,3000),(last_by_name,2000)):
                os.utime(folder,(stamp,stamp))
            prune_sessions(d,keep=1)
            self.assertEqual([p.name for p in Path(d).iterdir()],[latest.name])


if __name__=='__main__':
    unittest.main()

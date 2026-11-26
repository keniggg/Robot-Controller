"""Executable software test reference for an off-guest registry. Local SQLite only.
The production edge/domain are intentionally unrepresentable. No signer or native imports.
"""
import sqlite3
from pathlib import Path

TEST_DOMAIN='SIM-VT-ROBUST-06I/QUALIFICATION_ONLY/v1'
TEST_EDGE='SIM-VT-ROBUST-06I/TEST_EDGE'

class Ledger:
    def __init__(self,path):
        self.db=sqlite3.connect(path,timeout=3,isolation_level=None)
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.execute('CREATE TABLE IF NOT EXISTS machine (id INTEGER PRIMARY KEY CHECK(id=1),instance TEXT NOT NULL,epoch INTEGER NOT NULL)')
        self.db.execute('''CREATE TABLE IF NOT EXISTS reservations (
            seq INTEGER PRIMARY KEY AUTOINCREMENT, edge TEXT UNIQUE NOT NULL, trial TEXT UNIQUE NOT NULL,
            nonce TEXT UNIQUE NOT NULL, ticket TEXT UNIQUE NOT NULL, instance TEXT NOT NULL, epoch INTEGER NOT NULL,
            status TEXT NOT NULL)''')

    def fixture_fence(self,instance):
        """Test-only stand-in for an external non-rollback hypervisor authority."""
        self.db.execute('BEGIN IMMEDIATE')
        try:
            self.db.execute('INSERT INTO machine VALUES(1,?,1) ON CONFLICT(id) DO UPDATE SET instance=excluded.instance,epoch=epoch+1',(instance,))
            epoch=self.db.execute('SELECT epoch FROM machine WHERE id=1').fetchone()[0]
            self.db.commit()
            return epoch
        except BaseException:
            self.db.rollback()
            raise

    def reserve(self,request,trusted_utc_ns):
        if request['domain']!=TEST_DOMAIN or request['edge']!=TEST_EDGE:
            raise ValueError('TEST_DOMAIN_REQUIRED')
        if not 0<request['issued_at_ns']<=trusted_utc_ns<request['expires_at_ns']:
            raise ValueError('EXPIRED_OR_FUTURE')
        self.db.execute('BEGIN IMMEDIATE')
        try:
            current=self.db.execute('SELECT instance,epoch FROM machine WHERE id=1').fetchone()
            if current!=(request['instance'],request['epoch']):raise ValueError('FENCE_STALE')
            try:
                result=self.db.execute('''INSERT INTO reservations(edge,trial,nonce,ticket,instance,epoch,status)
                    VALUES(?,?,?,?,?,?,'PERMANENTLY_RESERVED')''',tuple(request[k] for k in ('edge','trial','nonce','ticket','instance','epoch')))
            except sqlite3.IntegrityError as exc:raise ValueError('ALREADY_SPENT') from exc
            self.db.commit()
            return result.lastrowid
        except BaseException:
            self.db.rollback()
            raise

    def close_unknown(self,seq):
        result=self.db.execute("UPDATE reservations SET status='OUTCOME_UNKNOWN_PERMANENTLY_CLOSED' WHERE seq=? AND status='PERMANENTLY_RESERVED'",(seq,))
        if result.rowcount!=1: raise ValueError('INVALID_CLOSE')

    def state(self,seq):
        return self.db.execute('SELECT status FROM reservations WHERE seq=?',(seq,)).fetchone()[0]

    def close(self):self.db.close()

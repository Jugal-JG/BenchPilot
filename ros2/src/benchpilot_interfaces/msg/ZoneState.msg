# Who holds a zone now. Published (latched) on every change.
string zone
string holder        # empty = nobody
uint64 seq           # goes up by one on every change

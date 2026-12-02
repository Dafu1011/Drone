import os,json,sqlite3,shutil,time
from pathlib import Path
import yaml
root=Path(os.environ['APPDATA'])/'com.follow/clash'
prefs=root/'shared_preferences.json'
p=json.loads(prefs.read_text(encoding='utf-8-sig'))
c=json.loads(p['flutter.config'])
active=yaml.safe_load((root/'config.yaml').read_text(encoding='utf-8-sig'))
assert active['dns'].get('fake-ip-filter-mode','blacklist')=='blacklist'
backup=root/('backup-cloudflare-direct-'+time.strftime('%Y%m%d-%H%M%S'))
backup.mkdir()
shutil.copy2(prefs,backup/prefs.name)
shutil.copy2(root/'config.yaml',backup/'config.yaml')
db=sqlite3.connect(root/'database.sqlite')
with sqlite3.connect(backup/'database.sqlite') as dest: db.backup(dest)
# Preserve the effective DNS configuration while enabling the supported DNS override.
dns=active['dns'].copy()
filters=list(dns.get('fake-ip-filter',[]))
for item in ['+.argotunnel.com','+.cfargotunnel.com','+.trycloudflare.com','api.cloudflare.com']:
 if item not in filters: filters.append(item)
dns['fake-ip-filter']=filters
c['patchClashConfig']['dns']=dns
c['overrideDns']=True
rules=['PROCESS-NAME,cloudflared.exe,DIRECT','DOMAIN-SUFFIX,argotunnel.com,DIRECT','DOMAIN-SUFFIX,cfargotunnel.com,DIRECT','DOMAIN-SUFFIX,trycloudflare.com,DIRECT','DOMAIN,api.cloudflare.com,DIRECT']
# Use the application's global added-rules table; subscription updates retain these rules.
with db:
 for i,rule in enumerate(rules):
  row=db.execute('select id from rules where value=?',(rule,)).fetchone()
  rid=row[0] if row else int(time.time()*1000000)+i
  if not row: db.execute('insert into rules(id,value) values(?,?)',(rid,rule))
  db.execute('insert or ignore into profile_rule_mapping(id,profile_id,rule_id,scene,"order") values(?,NULL,?,NULL,?)',(str(rid),rid,'z'+str(99-i)))
db.close()
p['flutter.config']=json.dumps(c,ensure_ascii=False,separators=(',',':'))
tmp=prefs.with_suffix('.json.new')
tmp.write_text(json.dumps(p,ensure_ascii=False),encoding='utf-8')
os.replace(tmp,prefs)
print('Backup:',backup)
print('Saved 5 direct rules and 4 DNS exclusions; other effective DNS settings preserved.')

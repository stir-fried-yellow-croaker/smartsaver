import base64, json

with open(r'C:\Users\yln11\.claude\projects\D--smartsaver\c20bdf37-0d99-4bac-9d10-0d43e2bccf8d\tool-results\bfw5jmo60.txt', 'r', encoding='utf-8') as f:
    data = json.load(f)

content = base64.b64decode(data['content']).decode('utf-8')
with open('D:/smartsaver/README_llm_pid_tuner.md', 'w', encoding='utf-8') as out:
    out.write(content)
print('Done, wrote', len(content), 'chars')
print(content[:2000])

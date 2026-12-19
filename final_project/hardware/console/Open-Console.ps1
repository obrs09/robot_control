$ErrorActionPreference = 'Stop'
$fieldAddress = '192.168.50.1'
$wifiAddresses = [Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces() | Where-Object {
    $_.OperationalStatus -eq 'Up' -and $_.NetworkInterfaceType -eq 'Wireless80211'
} | ForEach-Object {
    $_.GetIPProperties().UnicastAddresses
} | ForEach-Object {
    $_.Address.ToString()
}
if ($wifiAddresses -like '192.168.50.*') {
    Start-Process ("http://{0}:8780/" -f $fieldAddress)
    return
}
$robotAlias = 'roomba-pi'
$homeAddress = (ssh -T -G $robotAlias 2>$null | Select-String '^hostname ' | Select-Object -First 1).Line.Split(' ')[1]
if ($homeAddress -eq '192.168.0.5') {
    Start-Process ("http://{0}:8780/" -f $homeAddress)
    return
}
$options = @('-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=4')
$oneTimeCode = ssh @options $robotAlias 'python3 ~/.local/share/lighting-console/pair.py'
if ($LASTEXITCODE -eq 0 -and "$oneTimeCode" -match '^\d{8}$') {
    Start-Process ("http://{0}:8780/#pair={1}" -f $homeAddress,$oneTimeCode)
    return
}
throw 'Join the home Wi-Fi or LightingRobot, then open the console again.'

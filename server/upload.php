<?php
// Receives uploads from the 123\SmartBMS diagnostics service on GX devices.
// See docs/diagnostics.md in https://github.com/123electric/123SmartBMS-Venus
//
// Each upload is a gzipped text file. It is stored as it came in, under <storage_dir>/<device id>/,
// with a file name made up here. Support reads the files over FTP or SFTP.
//
// Settings can be changed in config.php next to this file, which returns an array, for example:
//   <?php return ['storage_dir' => '/home/account/123smartbms-venus-diagnostics', 'mail_to' => 'support@example.com'];
// Needs PHP 7.0 or later.

$settings = [
    // Must be outside the web root, so uploads can never be opened or run through the web server.
    // The script is meant for <web root>/123smartbms-venus/diagnostics/, so three levels up is next to the web root.
    'storage_dir' => dirname(__DIR__, 3) . '/123smartbms-venus-diagnostics',
    // The repo is public, so this token is public too. It only keeps casual noise out.
    'token' => '123SmartBMS-Venus-diagnostics',
    'max_body_bytes' => 1048576,            // one upload, gzipped
    'max_unpacked_bytes' => 16777216,       // one upload, unpacked
    'max_device_bytes_per_day' => 5242880,  // gzipped, per device id per UTC day
    'max_requests_per_ip_per_hour' => 60,
    'retention_days' => 90,
    // Device ids in this file (one per line, in the storage folder) get 410 Gone, which stops their uploads
    'stopped_devices_file' => 'stopped-devices.txt',
    // When set, a mail goes to this address when an upload contains a Python traceback
    'mail_to' => '',
];
if (is_file(__DIR__ . '/config.php')) {
    $override = require __DIR__ . '/config.php';
    if (is_array($override)) {
        $settings = array_merge($settings, $override);
    }
}

function reply($status, $text)
{
    http_response_code($status);
    header('Content-Type: text/plain; charset=utf-8');
    header('Cache-Control: no-store');
    echo $text, "\n";
    exit;
}

function header_value($name)
{
    return isset($_SERVER[$name]) ? (string)$_SERVER[$name] : '';
}

// Allows at most $max requests per hour per IP address. Stores a hash of the address, never the address itself.
function rate_ok($dir, $ip, $max)
{
    if (!is_dir($dir)) {
        @mkdir($dir, 0750, true);
    }
    $fh = @fopen($dir . '/' . substr(hash('sha256', $ip), 0, 16), 'c+');
    if ($fh === false) {
        return true;
    }
    flock($fh, LOCK_EX);
    $now = time();
    $times = [];
    foreach (explode("\n", stream_get_contents($fh)) as $t) {
        if ($t !== '' && $now - (int)$t < 3600) {
            $times[] = (int)$t;
        }
    }
    $ok = count($times) < $max;
    if ($ok) {
        $times[] = $now;
    }
    ftruncate($fh, 0);
    rewind($fh);
    fwrite($fh, implode("\n", $times));
    fflush($fh);
    flock($fh, LOCK_UN);
    fclose($fh);
    return $ok;
}

// Deletes uploads older than the retention period, and old rate limit files
function cleanup($storage, $days)
{
    $limit = time() - $days * 86400;
    foreach (glob($storage . '/*', GLOB_ONLYDIR) as $dir) {
        $name = basename($dir);
        if ($name === '_ratelimit') {
            foreach (glob($dir . '/*') as $file) {
                if (filemtime($file) < time() - 7200) {
                    @unlink($file);
                }
            }
        } elseif (preg_match('/^[0-9a-f]{12}$/', $name)) {
            foreach (glob($dir . '/*.txt.gz') as $file) {
                if (filemtime($file) < $limit) {
                    @unlink($file);
                }
            }
            @rmdir($dir); // only succeeds when the folder is empty
        }
    }
}

if (header_value('REQUEST_METHOD') !== 'POST') {
    reply(405, 'Method not allowed');
}
if (!hash_equals($settings['token'], header_value('HTTP_X_DIAG_TOKEN'))) {
    reply(403, 'Forbidden');
}
$device = strtolower(header_value('HTTP_X_DEVICE_ID'));
if (!preg_match('/^[0-9a-f]{12}$/', $device)) {
    reply(400, 'Bad device id');
}

$storage = rtrim($settings['storage_dir'], '/');
if (!is_dir($storage) && !@mkdir($storage, 0750, true)) {
    error_log('diagnostics upload: cannot create ' . $storage);
    reply(500, 'Storage not available');
}
if (!is_file($storage . '/.htaccess')) {
    // Only matters if storage_dir was set inside the web root after all (Apache only)
    @file_put_contents($storage . '/.htaccess',
        "<IfModule mod_authz_core.c>\nRequire all denied\n</IfModule>\n" .
        "<IfModule !mod_authz_core.c>\nOrder deny,allow\nDeny from all\n</IfModule>\n");
}

// Behind Cloudflare REMOTE_ADDR is a Cloudflare address. CF-Connecting-IP can be forged when the server is reached
// directly, but that only gets around this limit; the limits per device still apply.
$ip = header_value('HTTP_CF_CONNECTING_IP') !== '' ? header_value('HTTP_CF_CONNECTING_IP') : header_value('REMOTE_ADDR');
if (!rate_ok($storage . '/_ratelimit', $ip, $settings['max_requests_per_ip_per_hour'])) {
    reply(429, 'Too many requests');
}

$stopFile = $storage . '/' . $settings['stopped_devices_file'];
if (is_file($stopFile)) {
    $stopped = array_map('strtolower', array_map('trim', file($stopFile, FILE_IGNORE_NEW_LINES)));
    if (in_array($device, $stopped, true)) {
        reply(410, 'Diagnostics stopped for this device');
    }
}

$max = (int)$settings['max_body_bytes'];
if ((int)header_value('CONTENT_LENGTH') > $max) {
    reply(413, 'Too large');
}
$body = file_get_contents('php://input', false, null, 0, $max + 1);
if ($body === false || $body === '') {
    reply(400, 'Empty body');
}
if (strlen($body) > $max) {
    reply(413, 'Too large');
}
if (substr($body, 0, 2) !== "\x1f\x8b") {
    reply(415, 'Expected gzip');
}
$text = @gzdecode($body, (int)$settings['max_unpacked_bytes']);
if ($text === false) {
    reply(400, 'Not valid gzip or too large');
}

$deviceDir = $storage . '/' . $device;
if (!is_dir($deviceDir) && !@mkdir($deviceDir, 0750)) {
    error_log('diagnostics upload: cannot create ' . $deviceDir);
    reply(500, 'Storage not available');
}
$used = 0;
foreach (glob($deviceDir . '/' . gmdate('Ymd') . '-*.txt.gz') as $file) {
    $used += filesize($file);
}
if ($used + strlen($body) > (int)$settings['max_device_bytes_per_day']) {
    reply(429, 'Daily limit reached');
}

$name = gmdate('Ymd-His') . '-' . bin2hex(random_bytes(4)) . '.txt.gz';
if (file_put_contents($deviceDir . '/' . $name, $body, LOCK_EX) === false) {
    error_log('diagnostics upload: cannot write ' . $deviceDir . '/' . $name);
    reply(500, 'Storage not available');
}
@chmod($deviceDir . '/' . $name, 0640);

if ($settings['mail_to'] !== '' && strpos($text, 'Traceback (most recent call last)') !== false) {
    @mail($settings['mail_to'], '123SmartBMS diagnostics: traceback from ' . $device,
        "An upload from device $device contains a Python traceback.\nFile: $device/$name\n");
}

if (mt_rand(1, 20) === 1) {
    cleanup($storage, (int)$settings['retention_days']);
}

reply(200, 'OK');

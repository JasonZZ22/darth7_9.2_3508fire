param([string]$AssemblyPath)
$ErrorActionPreference = 'Stop'
$resolveHandler = [System.ResolveEventHandler] {
    param($sender, $eventArgs)
    [System.Reflection.Assembly]::ReflectionOnlyLoad($eventArgs.Name)
}
[AppDomain]::CurrentDomain.add_ReflectionOnlyAssemblyResolve($resolveHandler)
try {
    $assembly = [System.Reflection.Assembly]::ReflectionOnlyLoadFrom($AssemblyPath)
    $opcodes = @{}
    foreach ($field in [System.Reflection.Emit.OpCodes].GetFields()) {
        if ($field.FieldType -eq [System.Reflection.Emit.OpCode]) {
            $opcode = $field.GetValue($null)
            $opcodes[([int]$opcode.Value -band 0xFFFF)] = $opcode
        }
    }
    foreach ($type in $assembly.GetTypes()) {
        foreach ($method in $type.GetMethods([System.Reflection.BindingFlags]'Public,NonPublic,Static,Instance,DeclaredOnly')) {
            if ($type.Name -notin @('servoCTR', 'servoLink') -and $method.Name -ne 'serialPort1_DataReceived') { continue }
            if ($method.Name -in @('MulGetHardwareInfo', 'serch_COM', 'un_link_COM')) { continue }
            $body = $method.GetMethodBody()
            if (!$body) { continue }
            Write-Output ("METHOD {0}.{1}" -f $type.FullName, $method.ToString())
            $body.LocalVariables | ForEach-Object { Write-Output ("LOCAL {0} {1}" -f $_.LocalIndex, $_.LocalType) }
            $il = $body.GetILAsByteArray()
            $offset = 0
            while ($offset -lt $il.Length) {
                $start = $offset
                $code = [int]$il[$offset++]
                if ($code -eq 0xFE) { $code = 0xFE00 + [int]$il[$offset++] }
                $opcode = $opcodes[$code]
                if (!$opcode) { throw "Unknown opcode at $start" }
                $operand = ''
                switch ($opcode.OperandType.ToString()) {
                    'InlineNone' {}
                    'ShortInlineI' { $operand = [int]$il[$offset++]; if ($operand -gt 127) { $operand -= 256 } }
                    'ShortInlineVar' { $operand = $il[$offset++] }
                    'InlineVar' { $operand = [BitConverter]::ToUInt16($il, $offset); $offset += 2 }
                    'InlineI' { $operand = [BitConverter]::ToInt32($il, $offset); $offset += 4 }
                    'InlineI8' { $operand = [BitConverter]::ToInt64($il, $offset); $offset += 8 }
                    'ShortInlineR' { $operand = [BitConverter]::ToSingle($il, $offset); $offset += 4 }
                    'InlineR' { $operand = [BitConverter]::ToDouble($il, $offset); $offset += 8 }
                    'ShortInlineBrTarget' { $delta = [int]$il[$offset++]; if ($delta -gt 127) { $delta -= 256 }; $operand = 'IL_{0:X4}' -f ($offset + $delta) }
                    'InlineBrTarget' { $delta = [BitConverter]::ToInt32($il, $offset); $offset += 4; $operand = 'IL_{0:X4}' -f ($offset + $delta) }
                    'InlineSwitch' { $count = [BitConverter]::ToInt32($il, $offset); $offset += 4; $offset += 4 * $count; $operand = "$count targets" }
                    default {
                        $token = [BitConverter]::ToInt32($il, $offset)
                        $offset += 4
                        try {
                            if ($opcode.OperandType.ToString() -eq 'InlineString') { $operand = '"' + $method.Module.ResolveString($token) + '"' }
                            else { $operand = $method.Module.ResolveMember($token).ToString() }
                        } catch { $operand = '0x{0:X8}' -f $token }
                    }
                }
                Write-Output ('IL_{0:X4}: {1,-14} {2}' -f $start, $opcode.Name, $operand)
            }
        }
    }
} finally {
    [AppDomain]::CurrentDomain.remove_ReflectionOnlyAssemblyResolve($resolveHandler)
}

*** Settings ***
Suite Setup         Setup
Suite Teardown      Teardown
Test Setup          Reset Emulation
Test Teardown       Test Teardown
Resource            ${RENODEKEYWORDS}
Library             Collections

*** Test Cases ***
Verify Initialization
    Execute Command    path add @${PROJECT_ROOT}
    Execute Command    include @${LOAD_RESC}

    # Create every board's tester before starting, so no output is missed
    @{platform_yamls}=    Evaluate    $PLATFORM_YAMLS.split()
    @{testers}=    Create List
    FOR    ${platform_yaml}    IN    @{platform_yamls}
        ${platform}=    Evaluate    yaml.safe_load(pathlib.Path($platform_yaml).read_text())
        ${tester}=    Create Terminal Tester    sysbus.${platform['uart'][0]['renode_uart_id']}    machine=${platform['name']}
        Append To List    ${testers}    ${tester}
    END
    Start Emulation

    FOR    ${tester}    IN    @{testers}
        Wait For Line On Uart    Initializing...    testerId=${tester}
        Wait For Line On Uart    Done initializing.    testerId=${tester}
    END
